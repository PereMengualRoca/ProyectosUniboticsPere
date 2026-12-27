"""Simulador ligero del ejercicio Rescue People, para medir sin Unibotics.

Ejecuta rescue_people.py SIN modificarlo contra unos modulos HAL, WebGUI y
Frequency falsos. No sustituye a Gazebo: sirve para repetir la mision muchas
veces en condiciones controladas. Los parametros salen de los ficheros del
repositorio oficial RoboticsInfrastructure:

  - Camara ventral: 320 x 240 px, HFOV 1.02974 rad.
  - Dron: 5 m/s y 1 m/s2 por eje horizontal, 2 m/s2 en vertical.
  - Personas: planos de 1.5 x 3 m a ras de agua, con sus texturas y poses.

El reloj es virtual: avanza con la fisica y con el tiempo real de calculo del
programa (lo que tarda el propio simulador en dibujar no cuenta).

Uso:
  (descargar antes las texturas: ver el README)
  python3 simulador/simular.py rescue_people.py --recursos RoboticsInfrastructure
"""
import argparse
import collections
import contextlib
import io
import json
import math
import os
import re
import sys
import time
import types

import cv2
import numpy as np

cv2.setNumThreads(1)
reloj_real = time.perf_counter

ANCHO, ALTO, HFOV = 320, 240, 1.02974
FOCO = ANCHO/(2*math.tan(HFOV/2))
G, DT = 9.81, 0.01
V_LIM, A_LIM = 5.0, np.array([1.0, 1.0, 2.0])
Z_BARCO = 1.45
TEXTURA = 'CustomRobots/drone_assets/models/face{0}/materials/textures/face{0}.png'
CASCADE = 'resources/exercises/rescue_people/haarcascade_frontalface_default.xml'
# (x, y, yaw) de rescue_people_harmonic.world
MUNDO_OFICIAL = [(35, -35, -1.57), (42, -40, .57), (32, -39, 2.57),
                 (40, -34, 0), (25, -35, 1.11), (37, -31, -1.0)]
# Color de las personas: 'tenue' imita las capturas oficiales del ejercicio.
ASPECTOS = {'tenue': (.42, .47, .42), 'claro': (.8, .9, .8), 'apagado': (.40, .40, .34)}
# Ejes de la camara en el cuerpo del dron: derecha = -y, abajo = -x.
CAMARA = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.]])


def rotacion(r, p, y):
    cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


class Camara:
    """Dibuja lo que ve la camara ventral proyectando el plano z = 0."""

    def __init__(self, personas, recursos, aspecto, semilla, objetos):
        azar = np.random.default_rng(semilla)
        self.personas, self.texturas = personas, []
        for i in range(1, 7):
            im = cv2.imread(os.path.join(recursos, TEXTURA.format(i)), cv2.IMREAD_UNCHANGED)
            if im is None:
                sys.exit('No encuentro las texturas: revisa --recursos')
            im = im.astype(np.float32)
            im[:, :, :3] *= np.array(ASPECTOS[aspecto], np.float32)
            im = cv2.resize(im, (512, 1024))
            im[:, :, :3] *= im[:, :, 3:]/255.
            piramide = [im]
            for _ in range(5):
                piramide.append(cv2.resize(piramide[-1], None, fx=.5, fy=.5,
                                           interpolation=cv2.INTER_AREA))
            self.texturas.append(piramide)
        n = azar.normal(size=(64, 64)).astype(np.float32)
        n = cv2.copyMakeBorder(n, 4, 4, 4, 4, cv2.BORDER_WRAP)
        n = cv2.GaussianBlur(n, (0, 0), 1.5)[4:-4, 4:-4]
        self.mar = cv2.resize(n, (512, 512), interpolation=cv2.INTER_CUBIC)
        self.mar /= self.mar.std()
        self.objetos = [(azar.uniform(20, 55), azar.uniform(-50, -15), azar.uniform(.4, 1.2))
                        for _ in range(objetos)]
        self.ruido = [azar.normal(0, .007*255, (ALTO, ANCHO, 3)).astype(np.float32)
                      for _ in range(8)]
        self.k = 0

    def imagen(self, pos, actitud, t):
        s = 2                                    # se dibuja al doble y se reduce
        w, h = ANCHO*s, ALTO*s
        k = np.array([[FOCO*s, 0, (w-1)/2], [0, FOCO*s, (h-1)/2], [0, 0, 1.]])
        p = k @ CAMARA @ rotacion(*actitud).T
        hom = np.column_stack([p[:, 0], p[:, 1], -p @ pos])      # suelo -> imagen
        # Mar: color de la captura oficial con variaciones suaves de tono.
        uu, vv = np.meshgrid(np.arange(0, w+8, 8), np.arange(0, h+8, 8))
        g = np.einsum('ij,jkl->ikl', np.linalg.inv(hom),
                      np.stack([uu, vv, np.ones_like(uu)]).astype(float))
        x, y = (g[0]/g[2]).astype(np.float32), (g[1]/g[2]).astype(np.float32)
        tono = cv2.remap(self.mar, ((x+t*.6)*8.5) % 512, (y*8.5) % 512, cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_WRAP)
        tono = cv2.resize(tono, (w, h), interpolation=cv2.INTER_LINEAR)
        img = np.empty((h, w, 3), np.float32)
        img[:] = (121, 109, 81)
        img += tono[..., None]*np.array([3, 3, 3.5], np.float32)
        for ox, oy, r in self.objetos:           # restos flotando, sin cara
            c = hom @ np.array([ox, oy, 1.])
            if c[2] > 0:
                u, radio = c[:2]/c[2], max(1, int(r*FOCO*s/pos[2]/2))
                if -200 < u[0] < w+200 and -200 < u[1] < h+200:
                    cv2.ellipse(img, (int(u[0]), int(u[1])), (radio, max(1, radio//2)),
                                30, 0, 360, (150, 150, 140), -1, cv2.LINE_AA)
        ppm = FOCO*s/pos[2]
        for i, (px, py, yaw) in enumerate(self.personas):
            c = hom @ np.array([px, py, 1.])
            if c[2] <= 0:
                continue
            u, radio = c[:2]/c[2], 2*ppm
            if not (-radio < u[0] < w+radio and -radio < u[1] < h+radio):
                continue
            nivel = 0
            while nivel < 5 and 512/1.5/2**nivel > 1.6*ppm:
                nivel += 1
            tx = self.texturas[i % 6][nivel]
            th, tw = tx.shape[:2]
            a = np.array([[1.5/tw, 0, -.75], [0, -3./th, 1.5], [0, 0, 1.]])
            cy, sy = math.cos(yaw), math.sin(yaw)
            m = np.array([[cy, -sy, px], [sy, cy, py], [0, 0, 1.]])
            capa = cv2.warpPerspective(tx, hom @ m @ a, (w, h), flags=cv2.INTER_LINEAR,
                                       borderMode=cv2.BORDER_CONSTANT)
            img = img*(1-capa[:, :, 3:]/255.)+capa[:, :, :3]
        img = cv2.resize(img, (ANCHO, ALTO), interpolation=cv2.INTER_AREA)
        img += self.ruido[self.k % 8]
        self.k += 1
        return np.clip(img, 0, 255).astype(np.uint8)

    def cara(self, i):
        """Posicion real de la cara: 1 m por encima del centro del plano."""
        px, py, yaw = self.personas[i]
        return np.array([px-math.sin(yaw), py+math.cos(yaw)])


class Dron:
    """Fisica simplificada: controlador de velocidad de Gazebo + retardos."""

    def __init__(self, op):
        self.op, self.azar = op, np.random.default_rng(op.semilla)
        personas = list(MUNDO_OFICIAL)
        if op.aleatorio:
            personas = []
            while len(personas) < op.n:
                p = (self.azar.uniform(24, 56), self.azar.uniform(-42.5, -18),
                     self.azar.uniform(-3.14, 3.14))
                if all(math.hypot(p[0]-q[0], p[1]-q[1]) > 3.6 for q in personas):
                    personas.append(p)
        if op.ejes == 'web':                     # x = Norte, y = Oeste
            personas = [(y, -x, yaw-math.pi/2) for x, y, yaw in personas]
        self.camara = Camara(personas, op.recursos, op.aspecto, op.semilla, op.objetos)
        self.t, self.resto, self.ultimo = 0., 0., reloj_real()
        self.p, self.v, self.acel = np.array([0, 0, Z_BARCO]), np.zeros(3), np.zeros(3)
        self.yaw, self.orden, self.cola = 0., ('quieto',), collections.deque()
        self.estado = 0                          # 0-1 en el barco, 2-3 volando, 4 aterrizando
        self.historia, self.t_pose = collections.deque(maxlen=600), 0.
        self.pose, self.recorrido, self.aterrizado = None, [], None
        self.avanzar(0.3)

    def actitud(self):
        return math.atan2(-self.acel[1], G), math.atan2(self.acel[0], G), self.yaw

    def avanzar(self, segundos):
        total = segundos+self.resto
        pasos = max(0, int(round(total/DT)))
        self.resto = total-pasos*DT
        for _ in range(pasos):
            self.t += DT
            while self.cola and self.cola[0][0] <= self.t:
                self.orden = self.cola.popleft()[1]
            o, giro = self.orden, 0.
            if o[0] == 'velocidad':              # en ejes del cuerpo
                deseada = rotacion(*self.actitud()) @ np.clip(o[1:4], -V_LIM, V_LIM)
                giro = o[4]
            elif o[0] == 'posicion':             # HAL limita esta orden a 1 m/s
                e = np.array(o[1:4])-self.p
                deseada = e*min(1, 1/max(1e-6, np.abs(e).max()))
            else:
                deseada = np.zeros(3)
            if self.estado in (0, 1):
                deseada = np.zeros(3)
            quiere = np.clip(1.65*(deseada-self.v), -A_LIM, A_LIM)
            self.acel += (quiere-self.acel)*DT/.18
            self.v += self.acel*DT+self.azar.normal(0, .004, 3)
            self.p = self.p+self.v*DT
            self.yaw += np.clip(giro, -3, 3)*DT
            suelo = Z_BARCO if math.hypot(self.p[0], self.p[1]) < .8 else 0.
            if self.p[2] <= suelo and self.v[2] <= 0:
                self.p[2], self.v[2], self.acel[2] = suelo, 0, max(0, self.acel[2])
                self.v[:2] *= .8
            self.historia.append((self.t, self.p.copy(), self.actitud(), self.v.copy()))
            if self.t >= self.t_pose:            # la telemetria llega a saltos
                self.t_pose = self.t+self.azar.uniform(.8, 1.2)/self.op.hz_pose
                self.pose = self.historia[max(0, len(self.historia)-1-int(.05/DT))]
            if int(self.t*100) % 10 == 0:
                self.recorrido.append((round(self.t, 2), *[round(float(c), 3) for c in self.p]))

    def entrar(self):
        """El tiempo de calculo del programa tambien hace avanzar la simulacion."""
        self.avanzar((reloj_real()-self.ultimo)*self.op.rtf)

    def salir(self, valor=None):
        self.ultimo = reloj_real()
        return valor

    def mandar(self, *orden):
        self.entrar()
        self.cola.append((self.t+.06, orden))
        self.salir()


class Fin(BaseException):
    pass


def instalar_modulos(d, op):
    """Crea HAL, WebGUI y Frequency con la misma interfaz que Unibotics."""
    hal, gui, frec = (types.ModuleType(n) for n in ('HAL', 'WebGUI', 'Frequency'))
    ultima, pantalla, tick_previo = {'k': -1, 'img': None}, {}, {'t': 0., 'foto': 0.}

    def camara():
        d.entrar()
        k = int((d.t-op.retardo)*op.fps)
        if k != ultima['k']:
            t = max(k/op.fps, d.historia[0][0])
            i = int(np.clip(round((t-d.historia[0][0])/DT), 0, len(d.historia)-1))
            ultima.update(k=k, img=d.camara.imagen(d.historia[i][1], d.historia[i][2], t))
        return d.salir(ultima['img'].copy())

    def lectura(f):
        def leer():
            d.entrar()
            return d.salir(f())
        return leer

    def despegar(altura=3):
        d.entrar()
        if d.estado not in (2, 3):
            d.avanzar(.5)
            d.estado = 2
            while abs(d.pose[1][2]-altura) >= .25:
                d.cola.append((d.t, ('posicion', d.pose[1][0], d.pose[1][1], altura)))
                d.avanzar(.1)
            d.avanzar(.1)
            d.estado = 3
        d.salir()

    def aterrizar():
        d.entrar()
        d.estado, inicio = 4, d.t
        d.avanzar(.1)
        z0 = d.pose[1][2]
        while d.t-inicio < 60:
            d.cola.append((d.t, ('velocidad', 0, 0, -.5, 0)))
            d.avanzar(.1)
            if abs(d.pose[3][2]) < .1 and abs(d.pose[1][2]-z0) > .1:
                break
        d.avanzar(.2)
        d.estado, d.aterrizado = 0, (d.t, d.p.copy())
        d.salir()

    def tick(hz=50):
        d.entrar()
        if d.t-tick_previo['t'] < op.rtf/hz:
            d.avanzar(op.rtf/hz-(d.t-tick_previo['t']))
        tick_previo['t'] = d.t
        if op.capturas and op.guardar and d.t-tick_previo['foto'] >= op.capturas:
            tick_previo['foto'] = d.t
            for lado, im in pantalla.items():
                cv2.imwrite('%s_%s_%05.1f.png' % (op.guardar, lado, d.t), im)
        if d.t > op.tmax or d.aterrizado:
            raise Fin
        d.salir()

    def dormir(s):
        d.entrar()
        d.avanzar(s*op.rtf)
        d.salir()

    hal.get_ventral_image = hal.get_frontal_image = camara
    hal.get_position = lectura(lambda: [float(c) for c in d.pose[1]])
    hal.get_orientation = lectura(lambda: [float(c) for c in d.pose[2]])
    hal.get_velocity = lectura(lambda: [float(c) for c in rotacion(*d.pose[2]).T @ d.pose[3]])
    hal.get_landed_state = lectura(lambda: d.estado)
    hal.set_cmd_vel = lambda vx, vy, vz, az: d.mandar('velocidad', vx, vy, vz, az)
    hal.set_cmd_pos = lambda x, y, z, az: d.mandar('posicion', x, y, z)
    hal.takeoff, hal.land = despegar, aterrizar
    gui.showImage = lambda im: pantalla.__setitem__('camara', im.copy())
    gui.showLeftImage = lambda im: pantalla.__setitem__('mapa', im.copy())
    frec.tick = tick
    sys.modules.update(HAL=hal, WebGUI=gui, Frequency=frec)
    time.monotonic = lectura(lambda: d.t/op.rtf+1000.)
    time.sleep = dormir


def evaluar(d, texto):
    """Compara las posiciones del informe con las caras reales del mundo."""
    dichas = [np.array([float(a), float(b)]) for a, b in
              re.findall(r'ID \d+: X=(-?[\d.]+) Y=(-?[\d.]+)', texto)]
    reales = [d.camara.cara(i) for i in range(len(d.camara.personas))]
    errores, usadas, falsas = [], set(), 0
    for q in dichas:
        dist = [np.linalg.norm(q-r) for r in reales]
        j = int(np.argmin(dist)) if dist else -1
        if j >= 0 and dist[j] < 1.5 and j not in usadas:
            usadas.add(j)
            errores.append(float(dist[j]))
        else:
            falsas += 1
    fin = d.aterrizado
    return dict(semilla=d.op.semilla, encontradas=len(errores), personas=len(reales),
                falsas=falsas,
                error_medio_m=round(float(np.mean(errores)), 3) if errores else None,
                error_max_m=round(float(np.max(errores)), 3) if errores else None,
                tiempo_s=round(fin[0], 1) if fin else None,
                error_aterrizaje_m=round(float(np.hypot(*fin[1][:2])), 2) if fin else None)


def opciones():
    a = argparse.ArgumentParser(description='Simulador ligero de Rescue People')
    a.add_argument('programa')
    a.add_argument('--recursos', default='RoboticsInfrastructure',
                   help='carpeta con el repositorio RoboticsInfrastructure')
    a.add_argument('--semilla', type=int, default=0)
    a.add_argument('--aleatorio', action='store_true', help='personas en posiciones al azar')
    a.add_argument('--n', type=int, default=6, help='personas si el mundo es aleatorio')
    a.add_argument('--objetos', type=int, default=0, help='restos flotando sin cara')
    a.add_argument('--aspecto', default='tenue', choices=list(ASPECTOS))
    a.add_argument('--ejes', default='gazebo', choices=['gazebo', 'web'])
    a.add_argument('--retardo', type=float, default=.25, help='retardo de la camara [s]')
    a.add_argument('--fps', type=float, default=15)
    a.add_argument('--hz_pose', type=float, default=20)
    a.add_argument('--rtf', type=float, default=1., help='factor de tiempo real (<1: va lento)')
    a.add_argument('--tmax', type=float, default=900)
    a.add_argument('--guardar', help='prefijo para guardar recorrido (.json) e imagenes')
    a.add_argument('--capturas', type=float, default=0, help='guardar la interfaz cada N s')
    a.add_argument('--silencio', action='store_true')
    return a.parse_args()


def main():
    op = opciones()
    d = Dron(op)
    instalar_modulos(d, op)
    with open(op.programa, encoding='utf-8') as f:
        codigo = f.read().replace('/'+CASCADE, os.path.join(os.path.abspath(op.recursos), CASCADE))
    salida = io.StringIO()

    class Doble:
        def write(self, x):
            salida.write(x)
            if not op.silencio:
                sys.__stdout__.write(x)

        def flush(self):
            pass

    d.salir()
    with contextlib.redirect_stdout(Doble()), contextlib.suppress(Fin):
        exec(compile(codigo, op.programa, 'exec'), {'__name__': '__main__'})
    r = evaluar(d, salida.getvalue())
    if op.guardar:
        with open(op.guardar+'.json', 'w', encoding='utf-8') as f:
            json.dump(dict(resultado=r, personas=d.camara.personas, recorrido=d.recorrido,
                           consola=salida.getvalue()), f)
    print('RESULTADO '+json.dumps(r))


if __name__ == '__main__':
    main()
