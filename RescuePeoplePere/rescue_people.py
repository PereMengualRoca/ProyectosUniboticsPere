import WebGUI
import HAL
import Frequency

# Enter sequential code!
import math
import time
from collections import deque
from itertools import permutations

import cv2
import numpy as np

# ============================ CONFIGURACION ============================
# --- Mision -------------------------------------------------------------
# GPS -> UTM 30N: los supervivientes estan 40.34 m al ESTE y 30.28 m al SUR
# del barco. En el mundo Gazebo del ejercicio x = Este, y = Norte. La web dice
# x = Norte, y = Oeste: si en la primera zona no hay nadie, se prueba la otra.
# Cada zona: centro (x, y) y tamano (x, y) que hay que cubrir, en metros.
ZONAS = (((40.34, -30.28), (36.0, 28.0)), ((-30.28, -40.34), (28.0, 36.0)))
PERSONAS_ESPERADAS = None    # Un entero (p. ej. 6) termina al encontrarlas todas
TIEMPO_MAX = 600.0           # Seguridad: pasado este tiempo, vuelve al barco [s]
CASCADE = '/resources/exercises/rescue_people/haarcascade_frontalface_default.xml'

# --- Alturas sobre el mar [m] ---------------------------------------------
Z_BARCO = 1.45               # Cubierta del barco
Z_VISTA = 28.0               # Vista general: una persona ocupa ~15 x 30 px
Z_CARA = 8.0                 # Verificacion de caras en vuelo
Z_DUDA = (5.5, 3.8)          # Si no se confirma a Z_CARA, se acerca mas
Z_BARRIDO = 6.0              # Barrido clasico de emergencia

# --- Camara ventral (320 x 240, HFOV del modelo SDF) ----------------------
HFOV = 1.02974
RETARDO = 0.25               # Valor inicial; se autocalibra durante el vuelo

# --- Dron: limites del controlador de Gazebo (5 m/s y 1 m/s2 por eje) ------
V_MAX, ACEL, ACEL_Z = 4.8, 0.85, 1.6
KP, ADELANTO = 1.0, 0.55     # Ganancia y compensacion del retraso del dron [s]

# --- Vision ---------------------------------------------------------------
CARA_M = 0.50                # Ancho aproximado de una cara [m]
CARA_PX = 50                 # Tamano al que se normaliza la cara antes de Haar
VECINOS = 9                  # minNeighbors: alto, porque el recorte ya va alineado
ACIERTOS = 3                 # Fotogramas distintos con cara para confirmar


# ============================ UTILIDADES ===============================
def rotacion(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def tiempo_tramo(a, b):
    """Tiempo minimo entre dos puntos: cada eje acelera, va a tope y frena."""
    t = 0.0
    for d, acel in zip(np.abs(np.subtract(a, b)), (ACEL, ACEL, ACEL_Z)):
        crucero = V_MAX*V_MAX/acel
        t = max(t, 2*math.sqrt(d/acel) if d < crucero else d/V_MAX+V_MAX/acel)
    return t


def mejor_orden(inicio, puntos, fin):
    """Orden de visita mas rapido (exacto hasta 7 puntos; despues, 2-opt)."""
    def coste(orden):
        ruta = [inicio]+[puntos[i] for i in orden]+[fin]
        return sum(tiempo_tramo(p, q) for p, q in zip(ruta, ruta[1:]))
    n = len(puntos)
    if n <= 7:
        return list(min(permutations(range(n)), key=coste))
    orden, resto = [], set(range(n))
    while resto:
        actual = puntos[orden[-1]] if orden else inicio
        orden.append(min(resto, key=lambda i: tiempo_tramo(actual, puntos[i])))
        resto.remove(orden[-1])
    mejora = True
    while mejora:
        mejora = False
        for i in range(n-1):
            for j in range(i+2, n+1):
                nuevo = orden[:i]+orden[i:j][::-1]+orden[j:]
                if coste(nuevo) < coste(orden)-1e-6:
                    orden, mejora = nuevo, True
    return orden


# ============================== VISION =================================
class Vision:
    def __init__(self):
        self.haar = cv2.CascadeClassifier(CASCADE)
        if self.haar.empty():
            raise RuntimeError('No se pudo cargar el Haar Cascade')
        self.previa = None
        self.w, self.h = 320, 240

    @property
    def foco(self):
        return self.w/(2*math.tan(HFOV/2))

    def nueva_imagen(self):
        """Devuelve la imagen ventral solo si ha cambiado desde la ultima vez."""
        img = HAL.get_ventral_image()
        if not isinstance(img, np.ndarray) or img.ndim != 3 or img.size == 0:
            return None
        muestra = img[::16, ::16].copy()
        if self.previa is not None and np.array_equal(muestra, self.previa):
            return None
        self.previa = muestra
        self.h, self.w = img.shape[:2]
        return img

    def manchas(self, img, z):
        """Objetos que no son mar, con el tamano de una persona."""
        ppm = self.foco/z                                  # pixeles por metro
        suave = cv2.GaussianBlur(img, (3, 3), 0)
        # Color local del mar: mediana en una ventana de unos 5 m. Asi no
        # molestan ni los reflejos ni los cambios suaves de tono del agua.
        mini = cv2.resize(suave, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
        mar = cv2.medianBlur(mini, int(np.clip(5.0*ppm/4, 9, 55)) | 1)
        mar = cv2.resize(mar, (self.w, self.h), interpolation=cv2.INTER_LINEAR)
        b, g, r = cv2.split(cv2.absdiff(suave, mar))
        dif = cv2.add(cv2.add(b, g), r)
        umbral = max(20.0, 5.0*float(np.median(dif[::6, ::6])))
        mascara = (dif > umbral).astype(np.uint8)
        k = max(3, int(0.12*ppm) | 1)
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
        n, etiquetas, datos, _ = cv2.connectedComponentsWithStats(mascara)
        salida = []
        for i in range(1, n):
            x, y, w, h, area = datos[i]
            if not 0.30*ppm*ppm < area < 6.0*ppm*ppm or max(w, h) > 5.0*ppm:
                continue
            ys, xs = np.nonzero(etiquetas[y:y+h, x:x+w] == i)
            puntos = np.column_stack((xs+x, ys+y)).astype(np.float32)
            entera = x > 1 and y > 1 and x+w < self.w-1 and y+h < self.h-1
            salida.append(dict(centro=puntos.mean(axis=0), puntos=puntos,
                               caja=(int(x), int(y), int(w), int(h)), entera=entera))
        salida.sort(key=lambda m: -len(m['puntos']))
        return salida[:25]

    def cara_en_mancha(self, gris, mancha, z, pista=None):
        """Endereza el cuerpo y pasa Haar solo por el recorte de la cabeza.

        La cabeza esta en uno de los dos extremos del eje mayor. Asi bastan
        recortes de 150 x 150 en lugar de 12 giros de la imagen completa."""
        ppm = self.foco/z
        escala, lado = CARA_PX/(CARA_M*ppm), 3*CARA_PX
        centro = mancha['centro']
        rel = mancha['puntos']-centro
        eje = np.linalg.eigh(np.cov(rel.T))[1][:, 1]
        intentos = [(s, a) for a in (0, -15, 15) for s in (1, -1)]
        if pista is not None:                       # lo que funciono la ultima vez
            eje = eje if float(eje@pista[0]) >= 0 else -eje
            intentos.sort(key=lambda p: (p[0] != 1, p[1] != pista[1]))
        for signo, extra in intentos:
            d = eje*signo
            cabeza = centro+d*(np.percentile(rel@d, 99)-CARA_M*ppm)
            giro = math.degrees(math.atan2(d[0], -d[1]))+extra
            m = cv2.getRotationMatrix2D((float(cabeza[0]), float(cabeza[1])), giro, escala)
            m[:, 2] += lado/2-cabeza
            recorte = cv2.warpAffine(gris, m, (lado, lado), flags=cv2.INTER_CUBIC,
                                     borderMode=cv2.BORDER_REPLICATE)
            recorte = cv2.normalize(recorte, None, 0, 255, cv2.NORM_MINMAX)
            caras = self.haar.detectMultiScale(
                recorte, scaleFactor=1.08, minNeighbors=VECINOS,
                minSize=(int(0.62*CARA_PX),)*2, maxSize=(int(1.6*CARA_PX),)*2)
            if len(caras):
                x, y, w, h = max(caras, key=lambda c: c[2])
                punto = cv2.invertAffineTransform(m) @ np.array([x+w/2, y+h/2, 1.0])
                return punto, (d, extra)
        return None

    def caras_en_imagen(self, gris, z):
        """Metodo clasico: Haar en toda la imagen girada cada 30 grados."""
        escala = max(1.0, 36.0/(CARA_M*self.foco/z))
        lado = int(math.hypot(self.w, self.h)*escala)
        encontradas = []
        for giro in range(0, 360, 30):
            m = cv2.getRotationMatrix2D((self.w/2, self.h/2), giro, escala)
            m[:, 2] += (lado/2-self.w/2, lado/2-self.h/2)
            girada = cv2.warpAffine(gris, m, (lado, lado), flags=cv2.INTER_CUBIC,
                                    borderMode=cv2.BORDER_REPLICATE)
            inversa = cv2.invertAffineTransform(m)
            for x, y, w, h in self.haar.detectMultiScale(girada, 1.1, 6, minSize=(26, 26),
                                                         maxSize=(90, 90)):
                p = inversa @ np.array([x+w/2, y+h/2, 1.0])
                if all(np.hypot(*(p-q)) > 0.5*CARA_M*self.foco/z for q in encontradas):
                    encontradas.append(p)
        return encontradas


# ============================== MISION =================================
class Mision:
    def __init__(self):
        self.vision = Vision()
        self.inicio = time.monotonic()
        self.poses = np.zeros((20000, 7))    # (t, x, y, z, roll, pitch, yaw)
        self.n = 0                           # poses guardadas
        self.agua = None                     # z del mar en el sistema de HAL
        self.retardo = RETARDO
        self.pistas = []                     # posibles personas
        self.obs = deque(maxlen=250)         # (pista, t, u, v) para calibrar
        self.t_imagen = self.t_calibra = self.t_gui = self.inicio
        self.fotogramas, self.ms_vision = 0, 0.0
        self.imagen, self.dibujos = None, []
        self.tiempos, self.estado, self.t_estado = {}, 'DESPEGUE', self.inicio
        self.plan = [('VISTA', z) for z in ZONAS]+[('BARRIDO', z) for z in ZONAS]
        self.etapa, self.clasico = -1, False
        self.ruta, self.recorrido = [], []
        self.celdas = self.visto = None
        self.motivo = 'Busqueda completa'

    # ---------- Estado del dron ----------
    def leer_dron(self):
        """Lee la telemetria y extrapola: HAL la refresca a saltos."""
        p, a = HAL.get_position(), HAL.get_orientation()
        v = HAL.get_velocity()
        ahora = time.monotonic()
        if p is None or a is None or len(p) < 3 or not np.all(np.isfinite([*p, *a])):
            return False
        if self.agua is None:
            # Normalmente HAL da la altura sobre el mar (1.45 m sobre el barco).
            # Si la diera respecto al barco, el mar estaria por debajo de cero.
            self.agua = 0.0 if p[2] > 0.7 else float(p[2])-Z_BARCO
        yaw = float(a[2])
        if self.n:                           # yaw continuo, sin salto en +-pi
            previo = self.poses[self.n-1, 6]
            yaw = previo+math.atan2(math.sin(yaw-previo), math.cos(yaw-previo))
        dato = (float(p[0]), float(p[1]), float(p[2])-self.agua, float(a[0]), float(a[1]), yaw)
        if self.n == 0 or not np.array_equal(self.poses[self.n-1, 1:], dato):
            if self.n == len(self.poses):
                self.poses = np.vstack((self.poses, np.zeros_like(self.poses)))
            self.poses[self.n] = (ahora,)+dato
            self.n += 1
        self.R = rotacion(*dato[3:])
        self.vel = self.R @ np.asarray(v if v is not None else (0, 0, 0), float)
        edad = min(0.3, ahora-self.poses[self.n-1, 0])
        self.pos = np.array(dato[:3])+self.vel*edad
        self.ahora = ahora
        return True

    def pose_en(self, t):
        """Pose interpolada en uno o varios instantes: (posicion, rotacion)."""
        ini = np.searchsorted(self.poses[:self.n, 0], np.min(t))
        h = self.poses[max(0, ini-1):self.n]
        q = [np.interp(t, h[:, 0], h[:, i]) for i in range(1, 7)]
        return np.array(q[:3]), rotacion(*q[3:])

    def proyectar(self, u, v, t, retardo=None):
        """Pixel -> (x, y) sobre el mar. Admite vectores."""
        pos, R = self.pose_en(np.asarray(t)-(self.retardo if retardo is None else retardo))
        f = self.vision.foco
        rayo = np.array([-(np.asarray(v)-(self.vision.h-1)/2)/f,
                         -(np.asarray(u)-(self.vision.w-1)/2)/f, -np.ones_like(np.asarray(u, float))])
        rayo = np.einsum('ij...,j...->i...', R, rayo)
        return pos[:2]-rayo[:2]*pos[2]/np.minimum(rayo[2], -0.3)

    def calibrar_retardo(self):
        """Busca el retardo camara-telemetria que deja mas quietas las pistas.

        Las personas no se mueven: si al acelerar o inclinarse el dron parecen
        moverse, es que se esta usando la pose de un instante equivocado."""
        if len(self.obs) < 20:
            return
        ids, t, u, v = (np.array(c) for c in zip(*self.obs))
        costes, prueba = [], np.arange(0.0, 1.41, 0.03)
        for r in prueba:
            xy = self.proyectar(u, v, t, r)
            costes.append(sum(np.abs(xy[:, ids == i]-np.median(xy[:, ids == i], axis=1,
                                                              keepdims=True)).sum()
                              for i in np.unique(ids)))
        k = int(np.argmin(costes))
        if max(costes) > 1.8*costes[k]:      # solo si la maniobra lo hace visible
            self.retardo += 0.5*(prueba[k]-self.retardo)

    # ---------- Control ----------
    def volar(self, objetivo, despues=None, v_max=V_MAX):
        """Perfil de velocidad casi optimo en tiempo, independiente por eje.

        Si 'despues' (el punto siguiente) sigue en el mismo sentido, se pasa
        por el objetivo sin frenar: solo se reserva distancia para el siguiente."""
        orden = np.zeros(3)
        falta = np.asarray(objetivo, float)-self.pos
        for i, acel in enumerate((ACEL, ACEL, ACEL_Z)):
            e = falta[i]-self.vel[i]*ADELANTO
            if i < 2 and despues is not None:
                resto = despues[i]-objetivo[i]
                if resto*falta[i] > 0 and abs(falta[1-i]) < max(3.0, abs(falta[i])):
                    e += resto
            rapidez = min(v_max if i < 2 else V_MAX, KP*abs(e), math.sqrt(2*acel*abs(e)))
            orden[i] = math.copysign(rapidez, e)
        if self.pos[2] < 2.5 and self.estado != 'VOLVER':     # nunca tocar el agua
            orden[2] = max(orden[2], 1.0)
        vx, vy, vz = self.R.T @ orden                         # mundo -> cuerpo
        giro = float(np.clip(self.yaw0-self.poses[self.n-1, 6], -0.6, 0.6))
        HAL.set_cmd_vel(float(vx), float(vy), float(vz), giro)

    def cambiar(self, estado):
        ahora = time.monotonic()
        self.tiempos[self.estado] = self.tiempos.get(self.estado, 0)+ahora-self.t_estado
        self.estado, self.t_estado = estado, ahora
        print('[%6.1f s] %s' % (ahora-self.inicio, estado), flush=True)

    # ---------- Percepcion ----------
    def percibir(self):
        img = self.vision.nueva_imagen()
        if img is None:
            return
        self.t_imagen = t = self.ahora
        z = self.pose_en(t-self.retardo)[0][2]
        self.imagen, self.dibujos = img, []
        if z < 3.0:
            return
        gris = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        dentro = self.a_la_vista(self.celdas, t, 16)
        self.visto[dentro] = np.minimum(self.visto[dentro]+1, 2)
        usadas = set()
        for m in self.vision.manchas(img, z):
            pista = self.asociar(m, t, z, usadas)
            if pista is None:
                continue
            if z < 12.0 and pista['caras'] < 2*ACIERTOS and (m['entera'] or z < 5.0):
                cara = self.vision.cara_en_mancha(gris, m, z, pista['orientacion'])
                if cara is not None:
                    pista['orientacion'] = cara[1]
                    self.anotar_cara(pista, cara[0], t, z)
                elif z < Z_CARA+1:
                    pista['fallos'] += 1
            self.dibujos.append((m['caja'], pista))
        if not self.clasico:
            self.quitar_fantasmas(t, z, usadas)
        elif z < 9.0:
            for p in self.vision.caras_en_imagen(gris, z):
                xy = self.proyectar(p[0], p[1], t)
                self.anotar_cara(self.pista_cercana(xy, 1.0, z, True), p, t, z)
        if t-self.t_calibra > 0.7:
            self.t_calibra = t
            self.calibrar_retardo()
        self.fotogramas += 1
        self.ms_vision += 1000*(time.monotonic()-t)

    def pista_cercana(self, xy, radio, z, crear, usadas=()):
        libres = [p for p in self.pistas if p['id'] not in usadas and p['estado'] != 'fantasma']
        cerca = min(libres, key=lambda p: np.hypot(*(p['xy']-xy)), default=None)
        if cerca is not None:
            d = np.hypot(*(cerca['xy']-xy))
            if d < radio:
                return cerca
            crear = crear and not (cerca['estado'] == 'descartada' and d < 2.5)
        if not crear:
            return None
        nueva = dict(id=len(self.pistas), xy=np.array(xy), n=0, caras=0, vistas=[],
                     estado='?', orientacion=None, tiempo=0.0, fallos=0, vacios=0,
                     desde_arriba=z > 12.0)
        self.pistas.append(nueva)
        return nueva

    def asociar(self, m, t, z, usadas):
        xy = self.proyectar(m['centro'][0], m['centro'][1], t)
        if np.hypot(*(xy-self.casa[:2])) < 8.0:               # es el barco
            return None
        pista = self.pista_cercana(xy, 1.4+0.05*z, z, m['entera'], usadas)
        if pista is None:
            return None
        usadas.add(pista['id'])
        if m['entera']:
            pista['n'] += 1
            peso = max(1.0/pista['n'], 0.15)
            pista['xy'] = pista['xy']+peso*(xy-pista['xy'])
            self.obs.append((pista['id'], t, m['centro'][0], m['centro'][1]))
        return pista

    def anotar_cara(self, pista, p, t, z):
        pista['caras'] += 1
        pista['vistas'].append((z*(1+np.hypot(*self.vel[:2])), t, p[0], p[1]))
        if pista['caras'] >= ACIERTOS and pista['estado'] not in ('OK', 'repetida'):
            x, y = self.posicion_cara(pista)
            otras = [self.posicion_cara(q) for q in self.pistas if q['estado'] == 'OK']
            if any(np.hypot(x-a, y-b) < 1.0 for a, b in otras):
                pista['estado'] = 'repetida'                  # la misma persona
                return
            pista['estado'] = 'OK'
            print('  Persona %d confirmada en (%.2f, %.2f)' % (self.confirmadas(), x, y), flush=True)

    def posicion_cara(self, pista):
        """Mediana de las vistas mas fiables (bajas y lentas)."""
        v = np.array(sorted(pista['vistas'])[:6])
        return np.median(self.proyectar(v[:, 2], v[:, 3], v[:, 1]), axis=1)

    def confirmadas(self):
        return sum(p['estado'] == 'OK' for p in self.pistas)

    def pendientes(self):
        # La zona ya se reviso desde arriba: lo que aparece nuevo a baja altura
        # (reflejos, espuma) solo cuenta si se le ha visto una cara.
        return [p for p in self.pistas if p['estado'] == '?'
                and (p['caras'] or (p['desde_arriba'] and p['n'] >= 5))
                and np.all(np.abs(p['xy']-self.centro) < self.area/2+4.0)]

    # ---------- Cobertura ----------
    def nueva_zona(self, centro, area, z):
        """Prepara la rejilla de cobertura y los puntos de observacion."""
        self.centro, self.area = self.casa[:2]+np.array(centro), np.array(area)
        gx = np.arange(-area[0]/2+0.5, area[0]/2)
        gy = np.arange(-area[1]/2+0.5, area[1]/2)
        self.celdas = np.stack(np.meshgrid(gx, gy), axis=-1).reshape(-1, 2)+self.centro
        self.visto = np.zeros(len(self.celdas), np.uint8)
        ancho = 2*z*math.tan(HFOV/2)
        self.huella = np.array([ancho*self.vision.h/self.vision.w, ancho])
        nx, ny = np.ceil(self.area/(0.90*self.huella)).astype(int)
        xs = self.centro[0]+((np.arange(nx)+0.5)/nx-0.5)*area[0]
        ys = self.centro[1]+((np.arange(ny)+0.5)/ny-0.5)*area[1]
        rutas = []
        for a, b, por_x in ((xs, ys, True), (ys, xs, False)):
            for fa in (a, a[::-1]):
                for fb in (b, b[::-1]):              # zigzag en todas sus variantes
                    puntos = [(i, j) for k, j in enumerate(fb) for i in (fa if k % 2 == 0 else fa[::-1])]
                    ruta = [np.array(p if por_x else p[::-1]) for p in puntos]
                    paradas = [self.pos[:2]]+ruta
                    rutas.append((sum(tiempo_tramo(p, q) for p, q in zip(paradas, paradas[1:])), ruta))
        self.ruta = min(rutas, key=lambda r: r[0])[1]
        self.z_ruta = z

    def a_la_vista(self, puntos, t, borde):
        """Que puntos del mar caen en la imagen, descontando un borde en pixeles."""
        w, h = self.vision.w-1, self.vision.h-1
        u = np.array([borde, w-borde, w-borde, borde])
        v = np.array([borde, borde, h-borde, h-borde])
        esquinas = self.proyectar(u, v, np.full(4, t)).T
        lado = np.roll(esquinas, -1, axis=0)-esquinas
        rel = np.asarray(puntos)[:, None, :]-esquinas[None]
        cruz = lado[:, 0]*rel[..., 1]-lado[:, 1]*rel[..., 0]
        return np.all(cruz <= 0, axis=1) | np.all(cruz >= 0, axis=1)

    def quitar_fantasmas(self, t, z, usadas):
        """Un candidato a la vista donde solo se ve mar era un error: fuera."""
        dudosas = [p for p in self.pendientes() if not p['caras']]
        if not dudosas or z > 12.0:
            return
        visibles = self.a_la_vista([p['xy'] for p in dudosas], t, 1.2*self.vision.foco/z)
        for p, visible in zip(dudosas, visibles):
            if p['id'] in usadas:
                p['vacios'] = 0
            elif visible:
                p['vacios'] += 1
                if p['vacios'] >= 6:
                    p['estado'] = 'fantasma'

    def cobertura(self):
        return 0.0 if self.visto is None else 100.0*float(np.mean(self.visto >= 2))

    # ---------- Maquina de estados ----------
    def despegar(self):
        while not self.leer_dron():
            time.sleep(0.05)
        self.casa, self.yaw0 = self.pos.copy(), self.poses[self.n-1, 6]
        if self.casa[2] > Z_BARCO+1.0:
            print('AVISO: el dron ya volaba; se toma (0, 0) como barco', flush=True)
            self.casa = np.array([0.0, 0.0, Z_BARCO])
        # Despegue corto: HAL.takeoff sube a 1 m/s; el resto se sube en ruta.
        limite = time.monotonic()+20
        HAL.takeoff(float(self.casa[2]+self.agua+0.9))
        while self.pos[2] < self.casa[2]+0.4 and time.monotonic() < limite:
            time.sleep(0.05)
            self.leer_dron()
        self.siguiente_etapa()

    def siguiente_etapa(self):
        self.etapa += 1
        if self.etapa >= len(self.plan):
            self.motivo = 'Busqueda completa sin hallazgos'
            return self.cambiar('VOLVER')
        modo, (centro, area) = self.plan[self.etapa]
        self.leer_dron()
        self.clasico = modo == 'BARRIDO'
        self.nueva_zona(centro, area, Z_BARRIDO if self.clasico else Z_VISTA)
        self.cambiar('BUSCAR')
        print('  %s centrada en (%.1f, %.1f)' % (modo, *self.centro), flush=True)

    def buscar(self):
        """Recorre los puntos de observacion y salta los que ya se han visto."""
        while self.ruta:
            p = self.ruta[0]
            suyas = np.all(np.abs(self.celdas-p) < 0.5*self.huella, axis=1)
            cerca = np.all(np.abs(p-self.pos[:2]) < 1.5) and abs(self.pos[2]-self.z_ruta) < 2.0
            if cerca or np.all(self.visto[suyas] >= 2):
                self.ruta.pop(0)
            else:
                break
        if not self.ruta:
            faltan = self.celdas[self.visto < 2]
            if len(faltan) and self.ahora-self.t_estado < 240:
                cerca = faltan[np.argmin(np.hypot(*(faltan-self.pos[:2]).T))]
                grupo = faltan[np.all(np.abs(faltan-cerca) < 0.4*self.huella, axis=1)]
                self.ruta.append(grupo.mean(axis=0))
            else:
                self.orden = []
                return self.cambiar('VERIFICAR')
        self.volar((*self.ruta[0], self.z_ruta), self.ruta[1] if len(self.ruta) > 1 else None,
                   2.0 if self.clasico else V_MAX)

    def verificar(self):
        """Pasa sobre cada candidato lo justo para verle la cara."""
        pendientes = {p['id']: p for p in self.pendientes()}
        if not pendientes:
            return self.cambiar('VOLVER') if self.confirmadas() else self.siguiente_etapa()
        self.orden = [i for i in self.orden if i in pendientes]
        if set(self.orden) != set(pendientes):
            ids = list(pendientes)
            puntos = [(*pendientes[i]['xy'], Z_CARA) for i in ids]
            parada = self.pos+self.vel*np.abs(self.vel)/(2*ACEL)
            self.orden = [ids[k] for k in mejor_orden(parada, puntos, self.casa)]
        actual = pendientes[self.orden[0]]
        despues = pendientes[self.orden[1]]['xy'] if len(self.orden) > 1 else self.casa[:2]
        # Altura: se baja solo si a Z_CARA no se ha podido confirmar.
        nivel = max(int(actual['fallos'] > 12)+int(actual['fallos'] > 24),
                    int(actual['tiempo'] > 1.5)+int(actual['tiempo'] > 3.0))
        z = ((Z_CARA,)+Z_DUDA)[nivel]
        # No hace falta llegar encima: basta con que entre entero en la imagen,
        # por el lado que deja mas cerca al siguiente.
        margen = np.array([0.20, 0.32])*z*(actual['fallos'] < 5 and actual['tiempo'] < 0.8)
        xy = np.clip(despues, actual['xy']-margen, actual['xy']+margen)
        self.volar((*xy, z), despues if margen.any() else None)
        if np.all(np.abs(self.pos[:2]-actual['xy']) < margen+0.8) and abs(self.pos[2]-z) < 1.0:
            actual['tiempo'] += min(0.1, self.dt)
        if actual['fallos'] > 45 or actual['tiempo'] > 6.0:
            actual['estado'] = 'descartada'
            print('  Objeto sin cara en (%.1f, %.1f)' % tuple(actual['xy']), flush=True)

    def volver(self):
        """Regresa bajando en diagonal y aterriza en cuanto esta centrado."""
        d = np.abs(self.casa[:2]-self.pos[:2])
        lejos = float(d.max())
        z = self.casa[2]+float(np.clip(0.6*(lejos-0.8), 0.45, 8.0))
        self.volar((*self.casa[:2], z))
        # La plataforma mide 0.9 m: si cuesta centrarse se admite algo mas de
        # error, pero nunca se aterriza fuera del barco.
        margen = 0.25 if self.ahora-self.t_estado < 60 else 0.40
        if (np.hypot(*d) < margen and np.hypot(*self.vel[:2]) < 0.25
                and self.pos[2]-self.casa[2] < 0.9):
            self.cambiar('ATERRIZAR')
            HAL.land()
            self.cambiar('FIN')
            self.informe()

    def paso(self):
        if self.estado == 'FIN':
            return
        if self.estado == 'DESPEGUE':
            return self.despegar()
        antes = self.ahora
        if not self.leer_dron():
            return HAL.set_cmd_vel(0.0, 0.0, 0.0, 0.0)        # sin telemetria: quieto
        self.dt = self.ahora-antes
        if self.estado in ('BUSCAR', 'VERIFICAR'):
            self.percibir()
            if self.ahora-self.inicio > TIEMPO_MAX:
                self.motivo = 'Tiempo maximo'
                self.cambiar('VOLVER')
            elif PERSONAS_ESPERADAS and self.confirmadas() >= PERSONAS_ESPERADAS:
                self.cambiar('VOLVER')
            elif self.ahora-self.t_imagen > 5.0:              # camara parada
                HAL.set_cmd_vel(0.0, 0.0, 0.0, 0.0)
                if self.ahora-self.t_imagen > 20.0:
                    self.motivo = 'Camara sin imagenes'
                    self.cambiar('VOLVER')
                return
        if self.estado == 'BUSCAR':
            self.buscar()
        elif self.estado == 'VERIFICAR':
            self.verificar()
        elif self.estado == 'VOLVER':
            self.volver()
        self.mostrar()

    # ---------- Interfaz e informe ----------
    def mostrar(self):
        if self.ahora-self.t_gui < 0.3:
            return
        self.t_gui = self.ahora
        self.recorrido.append(self.pos[:2].copy())
        colores = {'OK': (0, 255, 0), 'repetida': (0, 255, 0), '?': (0, 200, 255),
                   'descartada': (90, 90, 255), 'fantasma': (90, 90, 90)}
        if self.imagen is not None:
            im = self.imagen.copy()
            for (x, y, w, h), p in self.dibujos:
                cv2.rectangle(im, (x, y), (x+w, y+h), colores[p['estado']], 1)
            cv2.putText(im, '%s  personas: %d' % (self.estado, self.confirmadas()), (6, 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
            WebGUI.showImage(im)
        bajo = np.minimum(self.casa[:2], self.centro-self.area/2)-4
        alto = np.maximum(self.casa[:2], self.centro+self.area/2)+4
        esc = 400.0/max(alto-bajo)

        def px(p):                            # +x arriba, +y a la izquierda
            return int((alto[1]-p[1])*esc), int((alto[0]-p[0])*esc)+20
        mapa = np.full((420, 420, 3), 30, np.uint8)
        for c in self.celdas[self.visto >= 2][::2]:
            cv2.circle(mapa, px(c), 2, (60, 90, 60), -1)
        cv2.rectangle(mapa, px(self.centro-self.area/2), px(self.centro+self.area/2),
                      (170, 170, 170), 1)
        cv2.polylines(mapa, [np.array([px(p) for p in self.recorrido])], False, (200, 170, 60), 1)
        cv2.circle(mapa, px(self.casa), 5, (255, 255, 255), -1)
        for p in self.pistas:
            if p['estado'] != 'fantasma' and (p['caras'] or (p['desde_arriba'] and p['n'] >= 5)):
                cv2.circle(mapa, px(p['xy']), 4, colores[p['estado']], -1)
        cv2.circle(mapa, px(self.pos), 5, (255, 100, 100), -1)
        cv2.putText(mapa, '%.0f s  z=%.1f m  cobertura %.0f%%' % (
            self.ahora-self.inicio, self.pos[2], self.cobertura()), (8, 14),
            cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
        WebGUI.showLeftImage(mapa)

    def informe(self):
        print('\n=== RESUMEN: %s ===' % self.motivo)
        print('Tiempo total: %.1f s | Personas: %d | Cobertura de la zona: %.0f%%' % (
            time.monotonic()-self.inicio, self.confirmadas(), self.cobertura()))
        print('Vision: %d imagenes, %.1f ms de media | Retardo de camara estimado: %.2f s' % (
            self.fotogramas, self.ms_vision/max(1, self.fotogramas), self.retardo))
        print(' | '.join('%s %.1f s' % e for e in self.tiempos.items()))
        buenas = [p for p in self.pistas if p['estado'] == 'OK']
        for i, p in enumerate(buenas, 1):
            print('ID %d: X=%.2f Y=%.2f m' % (i, *self.posicion_cara(p)))
        for p in self.pistas:
            if p['estado'] == 'descartada':
                print('Objeto sin cara: X=%.1f Y=%.1f' % tuple(p['xy']))


mision = Mision()

while True:
    Frequency.tick()
    # Enter iterative code!
    mision.paso()
