"""Bateria de pruebas de rescue_people.py. Escribe resultados/pruebas.csv.

Uso (desde la raiz del repositorio):
  python3 simulador/evaluar.py --recursos RoboticsInfrastructure
"""
import argparse
import csv
import json
import os
import random
import statistics as st
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)

# Cada variante cambia UNA sola cosa del programa: (texto original, texto nuevo).
VARIANTES = {
    'completo': [],
    'sin_vista_general': [("self.plan = [('VISTA', z) for z in ZONAS]+[('BARRIDO', z) for z in ZONAS]",
                           "self.plan = [('BARRIDO', z) for z in ZONAS]")],
    'vista_a_15_m': [('Z_VISTA = 28.0', 'Z_VISTA = 15.0')],
    'caras_a_4_m': [('Z_CARA = 8.0', 'Z_CARA = 4.0'), ('Z_DUDA = (5.5, 3.8)', 'Z_DUDA = (3.8, 3.8)')],
    'subir_antes_de_avanzar': [('HAL.takeoff(float(self.casa[2]+self.agua+0.9))',
                                'HAL.takeoff(float(Z_VISTA+self.agua))'),
                               ('limite = time.monotonic()+20', 'limite = time.monotonic()+60')],
    'velocidad_3_ms': [('V_MAX, ACEL, ACEL_Z = 4.8,', 'V_MAX, ACEL, ACEL_Z = 3.0,')],
    'orden_de_aparicion': [('self.orden = [ids[k] for k in mejor_orden(parada, puntos, self.casa)]',
                            'self.orden = ids')],
    'ir_al_centro_de_cada_persona': [("margen = np.array([0.20, 0.32])*z*(", "margen = np.zeros(2)*z*(")],
    'sin_calibrar_retardo': [('            self.calibrar_retardo()\n', '            pass\n')],
}


def pruebas():
    lista = []

    def anadir(grupo, variante='completo', **condiciones):
        lista.append((grupo, variante, condiciones))
    for s in range(5):
        anadir('oficial', semilla=s)
    azar = random.Random(8)
    for s in range(50, 80):
        anadir('aleatorio', semilla=s, aleatorio=True, n=azar.randint(3, 8),
               retardo=round(azar.uniform(.05, .45), 2), hz_pose=azar.choice([5, 10, 20]),
               fps=azar.choice([8, 15, 25]), aspecto=azar.choice(['tenue', 'apagado', 'claro']),
               rtf=azar.choice([.5, .8, 1.]), objetos=azar.choice([0, 0, 1]))
    anadir('extremo:ejes_de_la_web', ejes='web')
    anadir('extremo:simulador_lento', rtf=.4, fps=6, hz_pose=5, retardo=.5, aspecto='apagado')
    anadir('extremo:6_objetos_sin_cara', objetos=6)
    anadir('extremo:nadie_en_el_mar', aleatorio=True, n=0)
    for v in VARIANTES:
        if v == 'sin_calibrar_retardo':
            continue
        for s in range(3):
            anadir('variante:oficial', v, semilla=s)
        for s in range(100, 110):
            anadir('variante:aleatorio', v, semilla=s, aleatorio=True, n=3+s % 6)
    for v in ('completo', 'sin_calibrar_retardo'):
        for s in range(100, 110):
            anadir('retardo_real_0.45', v, semilla=s, aleatorio=True, n=3+s % 6, retardo=.45)
    return lista


def ejecutar(prueba, programas, recursos):
    grupo, variante, cond = prueba
    orden = [sys.executable, os.path.join(AQUI, 'simular.py'), programas[variante],
             '--silencio', '--recursos', recursos]
    for k, v in cond.items():
        orden += ['--'+k] if v is True else ['--'+k, str(v)]
    r = subprocess.run(orden, capture_output=True, text=True)
    lineas = [x for x in r.stdout.splitlines() if x.startswith('RESULTADO ')]
    if not lineas:
        raise RuntimeError('%s %s: %s' % (grupo, variante, r.stderr[-800:]))
    return dict(grupo=grupo, variante=variante, **json.loads(lineas[0][10:]),
                condiciones=' '.join('%s=%s' % c for c in cond.items() if c[0] != 'semilla'))


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('--recursos', default='RoboticsInfrastructure')
    a.add_argument('--procesos', type=int, default=2)
    a.add_argument('--solo', default='', help='solo los grupos que empiezan por este texto')
    op = a.parse_args()
    with open(os.path.join(RAIZ, 'rescue_people.py'), encoding='utf-8') as f:
        base = f.read()
    with tempfile.TemporaryDirectory() as carpeta:
        programas = {}
        for nombre, cambios in VARIANTES.items():
            codigo = base
            for viejo, nuevo in cambios:
                if codigo.count(viejo) != 1:
                    sys.exit('La variante %s ya no encaja con el programa' % nombre)
                codigo = codigo.replace(viejo, nuevo)
            programas[nombre] = os.path.join(carpeta, nombre+'.py')
            with open(programas[nombre], 'w', encoding='utf-8') as f:
                f.write(codigo)
        lista = [p for p in pruebas() if p[0].startswith(op.solo)]
        with ThreadPoolExecutor(op.procesos) as hilos:
            filas = list(hilos.map(lambda p: ejecutar(p, programas, op.recursos), lista))
    # Una prueba parcial no sobrescribe los resultados completos.
    destino = os.path.join(RAIZ, 'resultados', 'parcial.csv' if op.solo else 'pruebas.csv')
    os.makedirs(os.path.dirname(destino), exist_ok=True)
    with open(destino, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(filas[0]))
        w.writeheader()
        w.writerows(filas)
    print('%-28s %-30s %4s %9s %7s %18s %7s %7s' % ('grupo', 'variante', 'n', 'personas', 'falsas',
                                                    'tiempo med(min-max)', 'err med', 'err max'))
    for g, v in dict.fromkeys((x['grupo'], x['variante']) for x in filas):
        q = [x for x in filas if (x['grupo'], x['variante']) == (g, v)]
        t = [x['tiempo_s'] for x in q if x['tiempo_s'] is not None]
        e = [x['error_medio_m']*x['encontradas'] for x in q if x['error_medio_m'] is not None]
        total = sum(x['encontradas'] for x in q)
        print('%-28s %-30s %4d %5d/%-3d %7d %6.1f (%.1f-%.1f) %7.3f %7.3f' % (
            g, v, len(q), total, sum(x['personas'] for x in q), sum(x['falsas'] for x in q),
            st.mean(t), min(t), max(t), sum(e)/max(1, total),
            max((x['error_max_m'] or 0) for x in q)))


if __name__ == '__main__':
    main()
