#!/usr/bin/env python3
"""
grabar_escenarios.py — un video por escenario de órdenes en lenguaje natural
=============================================================================
Cada clip levanta la Base REAL (AttaBot_Base.py --sim, con el agente de
lenguaje) y después Webots grabando. Le manda las órdenes como las escribiría
un usuario (BASE.AI|frase), confirma la propuesta con BASE.AI_OK y sobreimprime
en el video la orden, la propuesta en palabras y el estado de la misión, para
que el clip se entienda sin narración.

El orden de arranque es el de experimento_base_real.py: la Base toma el 6060 y
base_camera cae en modo solo-cámara. Los rótulos van al puerto de control de
base_camera (LABEL.n|texto). Necesita Ollama corriendo y render (no hay
--no-rendering con video).

Las tomas V* no pasan por el agente: mandan comandos de consola directo y
graban en 1080p con una vista oblicua (vista_oblicua) para que se vean la
carcasa y el ArUco de la tapa; los números de robot no se dibujan porque
tag_robots supone la vista cenital.

Uso:
    python tools/grabar_escenarios.py              # todos
    python tools/grabar_escenarios.py E2_buscar    # solo los que empiezan así
"""

import math
import os
import re
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from experimento_base_real import DEFAULT_BASE, Tail, kill_webots, python_base  # noqa: E402
from grabar_clips import ASPECTO, FOV_H, VIEWPOINT_RX, esperar  # noqa: E402

SIM = os.path.dirname(HERE)
BASE_DIR = DEFAULT_BASE
# Generado con (el 1 al centro, para que una formación alrededor de él quepa):
#   python3 tools/gen_world.py --robots 4 --arena 2.4,1.75 --leader 1 --obstacles 800,1150,150 1650,450,150 --targets rojo,1750,1200 verde,650,500 --start '1200,875;400,300;400,1450;2050,450' --colors '0.9 0.9 0.9;0.25 0.4 0.8;0.95 0.75 0.2;0.55 0.35 0.7' --out webots/worlds/demo_agente.wbt
MUNDO = os.path.join(SIM, 'webots', 'worlds', 'demo_agente.wbt')
# Para la toma de búsqueda: los robots juntos a la izquierda y el rojo lejos,
# así se los ve explorar (en demo_agente el 4 arranca al lado del rojo y lo
# encuentra en 14 s). El rojo no va en un rincón: a 300 mm de dos paredes la
# patrulla casi no pasa y en 10 min nadie lo encontró. Generado con:
#   python3 tools/gen_world.py --robots 4 --arena 2.4,1.75 --leader 1 --obstacles 1150,500,150 1250,1300,150 --targets rojo,1850,1150 verde,1550,350 --start '350,500;350,875;350,1250;650,875' --colors '0.9 0.9 0.9;0.25 0.4 0.8;0.95 0.75 0.2;0.55 0.35 0.7' --out webots/worlds/demo_busqueda.wbt
MUNDO_BUSQUEDA = os.path.join(SIM, 'webots', 'worlds', 'demo_busqueda.wbt')
OUTDIR = os.path.join(SIM, 'videos', 'escenarios')
CONTROL = ('127.0.0.1', 6059)

# Franja libre bajo la arena para los rótulos, en metros de piso, y altura de
# su primera línea en fracción del cuadro (la usa base_camera vía ATTABOT_LABEL_Y).
FRANJA_M = 0.62
MARGEN_M = 0.10


def vista_oblicua(ancho, alto, x_mm, y_mm, dist, elev):
    """Viewpoint que mira el punto (x_mm, y_mm) de la arena desde el lado de y
    grande (abajo en la cámara del lab, así x sigue a la derecha) a dist metros
    y elev grados sobre el piso. La orientación es Rz(90°)·Ry(elev): de mirar a
    +x pasa a mirar a +y y después baja la vista elev grados."""
    def qmul(a, b):
        w1, x1, y1, z1 = a
        w2, x2, y2, z2 = b
        return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)
    e = math.radians(elev)
    w, x, y, z = qmul((math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)),
                      (math.cos(e / 2), 0, math.sin(e / 2), 0))
    ang = 2 * math.acos(w)
    n = math.sqrt(x * x + y * y + z * z)
    tx, ty = x_mm / 1000 - ancho / 2, alto / 2 - y_mm / 1000
    return (f'Viewpoint {{\n  orientation {x / n:.4f} {y / n:.4f} {z / n:.4f} {ang:.4f}\n'
            f'  position {tx:.3f} {ty - dist * math.cos(e):.3f} {dist * math.sin(e):.3f}\n}}')


def encuadrar(mundo, oblicua=None):
    """Vista cenital con la arena arriba y la franja de texto abajo, de lado a
    lado: los rótulos encima de la arena tapaban la pared y a los robots.
    Devuelve el mundo original para restaurarlo y la altura de los rótulos."""
    with open(mundo) as f:
        original = f.read()
    m = re.search(r'floor[^}]*?size\s+([\d.]+)\s+([\d.]+)', original, re.S)
    alto = float(m.group(2))
    if oblicua:
        with open(mundo, 'w') as f:
            f.write(VIEWPOINT_RX.sub(vista_oblicua(float(m.group(1)), alto, *oblicua),
                                     original, count=1))
        return original, 0.015
    vspan = alto + MARGEN_M + FRANJA_M
    z = vspan / (2 * math.tan(FOV_H / 2) * ASPECTO)
    centro_y = alto / 2 + MARGEN_M - vspan / 2
    vista = (f'Viewpoint {{\n  orientation -0.5774 0.5774 0.5774 2.0944\n'
             f'  position 0 {centro_y:.3f} {z:.3f}\n}}')
    with open(mundo, 'w') as f:
        f.write(VIEWPOINT_RX.sub(vista, original, count=1))
    label_y = (MARGEN_M + alto) / vspan + 0.02
    return original, label_y


# Pasos: ('orden', frase) · ('pausa', s) · ('hasta', regex del log de la Base, timeout_s)
#        · ('consola', comando, rótulo): comando directo a la Base, sin el agente
# (nombre, aceleración del video, pasos[, opciones])
# opciones: 'vista' = oblicua (x_mm, y_mm, dist_m, elev_grados); 'mundo' = otro .wbt
ESCENARIOS = [
    # Tomas para mostrar la carcasa nueva y la tapa-marcador. El 1 está al centro
    # de demo_agente y los otros en las esquinas: la cámara apunta al centro y
    # los ve llegar.
    ('V1_agregacion', 1, [
        ('consola', 'BASE.CONGREGATION|1',
         'Agregación: el 2, el 3 y el 4 se reúnen alrededor del robot 1'),
        ('pausa', 75),
    ], {'vista': (1200, 980, 2.7, 38)}),
    ('V2_busqueda', 2, [
        ('consola', 'BASE.BUSCAR|rojo|reunir',
         'Búsqueda: exploran la arena hasta encontrar el objeto rojo y se reúnen ahí'),
        ('hasta', r'Reunidos|A los \d+s no están|Nadie encontró', 780),
        ('pausa', 8),
    ], {'vista': (1200, 900, 3.0, 45), 'mundo': MUNDO_BUSQUEDA}),
    # El líder tiene que estar lejos de las paredes: con el 1 contra la pared la
    # Base rechazaba la fila, y con el 4 cerca de la pared la pasaba a columna
    # y los seguidores se trababan contra la pared y el objeto rojo.
    ('E1_formacion', 2, [
        ('orden', 'formen una línea con el robot 1 de líder'),
        ('pausa', 70),
    ]),
    ('E1b_circulo', 2, [
        ('orden', 'hagan un círculo alrededor del robot 1'),
        ('pausa', 70),
    ]),
    ('E2_buscar_reunir', 2, [
        ('orden', 'busquen el objeto rojo y únanse todos ahí'),
        ('hasta', r'Reunidos|A los \d+s no están|Nadie encontró', 780),
        ('pausa', 6),
    ]),
    ('E3_interrupcion', 1, [
        ('orden', 'exploren la arena al azar'),
        ('pausa', 15),
        ('orden', '¡deténganse todos!'),
        ('pausa', 6),
    ]),
    ('E4_rechazo', 1, [
        ('orden', 'manda al robot 2 a 5000, 300'),
        ('pausa', 5),
        ('orden', 'tráiganme un café'),
        ('pausa', 5),
    ]),
]

# Fin de BASE.AI: hay propuesta, no la hay, o era STATUS y se ejecutó directo.
FIN_PROPUESTA = r'BASE\.AI_OK para enviarla|sin comando que enviar|Detecciones ArUco activas'
# Líneas que se muestran como estado: la misión y los rechazos de la Base (una
# formación que no cabe en la arena se rechaza, y sin esto el video parecía un
# robot que no obedecía).
ESTADO = re.compile(r'🔎|✅|⏱|^\[base\] ✗|\[Misión\]')
SIN_EMOJI = re.compile(r'[\U0001F300-\U0001FAFF☀-➿⬀-⯿️]')


def limpio(texto):
    """Sin emoji ni prefijos de log: la fuente de los rótulos de Webots no los dibuja."""
    return SIN_EMOJI.sub('', texto).replace('[base]', '').replace('[Misión]', '').strip()


class Grabacion:
    def __init__(self, nombre, aceleracion):
        self.nombre = nombre
        self.destino = os.path.join(OUTDIR, f'{nombre}.mp4')
        self.log_webots = os.path.join(OUTDIR, f'{nombre}.log')
        self.aceleracion = aceleracion
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.visto = 0

    def rotulo(self, n, texto):
        self.sock.sendto(f'LABEL.{n}|{texto}'.encode(), CONTROL)

    def consola(self, cmd):
        self.base.stdin.write(cmd + '\n')
        self.base.stdin.flush()
        print(f'    >>> {cmd}', flush=True)

    def nuevas(self):
        """Líneas de la Base que no se miraron todavía; actualiza el estado."""
        with self.bt.lock:
            lineas = self.bt.lines[self.visto:]
            self.visto = len(self.bt.lines)
        for linea in lineas:
            if ESTADO.search(linea):
                self.rotulo(2, limpio(linea))
                print(f'    {linea}', flush=True)
        return lineas

    def hasta(self, patron, timeout):
        rx = re.compile(patron)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if any(rx.search(l) for l in self.nuevas()):
                return True
            time.sleep(0.3)
        return False

    def orden(self, frase):
        self.rotulo(0, f'Orden: «{frase}»')
        self.rotulo(1, 'Pensando…')
        self.rotulo(2, '')
        self.nuevas()
        marca = len(self.bt.lines)
        self.consola(f'BASE.AI|{frase}')
        if not self.hasta(FIN_PROPUESTA, 60):
            self.rotulo(1, 'El modelo no respondió')
            return
        lineas = self.bt.lines[marca:]
        propuestas = [l.split('propuesta: ', 1)[1].split('   [')[0]
                      for l in lineas if 'propuesta: ' in l]
        if propuestas:
            self.rotulo(1, 'Propuesta: ' + '; '.join(propuestas) + '  →  confirmada')
            time.sleep(2.0)
            self.consola('BASE.AI_OK')
            return
        motivo = next((l.split('⚠', 1)[1] for l in lineas if '🤖 ⚠' in l), None) \
            or next((l.split('(no propuso comando)', 1)[1] for l in lineas
                     if '(no propuso comando)' in l), None) \
            or 'no es algo que el enjambre pueda hacer'
        self.rotulo(1, 'No se envía nada: ' + limpio(motivo))

    def correr(self, pasos, opciones=None):
        opciones = opciones or {}
        oblicua = opciones.get('vista')
        mundo = opciones.get('mundo', MUNDO)
        for p in (self.destino, self.log_webots):
            if os.path.exists(p):
                os.remove(p)
        original, label_y = encuadrar(mundo, oblicua)
        env = dict(os.environ, ATTABOT_MOVIE=self.destino,
                   ATTABOT_MOVIE_ACCEL=str(self.aceleracion),
                   ATTABOT_LABEL_Y=f'{label_y:.3f}',
                   ATTABOT_ROBOT_TAGS='0' if oblicua else '1')
        if oblicua:
            env['ATTABOT_MOVIE_SIZE'] = '1920x1080'
        env.setdefault('XAUTHORITY', os.path.expanduser('~/.Xauthority'))
        env.setdefault('XDG_RUNTIME_DIR', '/run/user/1000')
        env.setdefault('DISPLAY', ':0')
        raw = open(os.path.join(OUTDIR, f'{self.nombre}.base.log'), 'w')
        self.base = subprocess.Popen(
            [python_base(BASE_DIR), '-u', 'AttaBot_Base.py', '--sim', '--headless'],
            cwd=BASE_DIR, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, env=env)
        self.bt = Tail(self.base, 'base', raw)
        self.consola('4')
        webots = None
        try:
            if self.bt.wait_for('bind exitoso', 15) is None:
                print('  ✗ la Base no tomó el 6060')
                return False
            with open(self.log_webots, 'w') as lf:
                webots = subprocess.Popen(
                    ['flatpak', 'run', '--filesystem=home', 'com.cyberbotics.webots',
                     '--batch', '--mode=realtime', '--stdout', '--stderr', mundo],
                    stdout=lf, stderr=lf, env=env)
            if self.bt.wait_for('Robots encontrados', 120) is None:
                print('  ✗ la Base no encontró los robots')
                return False
            time.sleep(6)
            if self.aceleracion > 1:
                self.rotulo(3, f'Video acelerado ×{self.aceleracion}')
            for paso in pasos:
                if paso[0] == 'orden':
                    self.orden(paso[1])
                elif paso[0] == 'consola':
                    self.rotulo(0, paso[2])
                    self.consola(paso[1])
                elif paso[0] == 'pausa':
                    t0 = time.time()
                    while time.time() - t0 < paso[1]:
                        self.nuevas()
                        time.sleep(0.3)
                elif paso[0] == 'hasta':
                    if not self.hasta(paso[1], paso[2]):
                        print(f'    (no apareció {paso[1]!r} en {paso[2]}s)')
            self.sock.sendto(b'MOVIE_STOP', CONTROL)
            # 1080p tarda en codificarse: varios minutos para una toma de 10 min
            ok = esperar(self.log_webots, r'VIDEO LISTO', 420)
            print('  ✓ video cerrado' if ok else '  ✗ el video no se cerró')
            return ok
        finally:
            with open(mundo, 'w') as f:
                f.write(original)
            try:
                self.consola('BREAK')
            except (BrokenPipeError, ValueError):
                pass
            time.sleep(2)
            kill_webots()
            if webots:
                webots.terminate()
            self.base.terminate()
            raw.close()
            time.sleep(3)


def main():
    os.makedirs(OUTDIR, exist_ok=True)
    pedidos = sys.argv[1:]
    sel = [e for e in ESCENARIOS if not pedidos or any(e[0].startswith(p) for p in pedidos)]
    hechos = []
    for nombre, acel, pasos, *vista in sel:
        print(f'\n=== {nombre} (×{acel}) ===', flush=True)
        if Grabacion(nombre, acel).correr(pasos, *vista):
            hechos.append(nombre)
    print(f'\n=== {len(hechos)}/{len(sel)} videos ===')
    for n in hechos:
        p = os.path.join(OUTDIR, f'{n}.mp4')
        mb = os.path.getsize(p) / 1e6 if os.path.exists(p) else 0
        print(f'  {n:18s} {mb:5.1f} MB  {p}')


if __name__ == '__main__':
    main()
