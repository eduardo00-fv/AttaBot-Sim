"""
base_camera.py — Base virtual para Webots (supervisor)
=======================================================
Hace el papel de la cámara ArUco + base del lab, hablando el MISMO protocolo:

  - Responde REQUEST_POSITION de cada robot con POSITION_RESPONSE|x|y|θ en el
    marco "de cámara" del lab (origen esquina sup-izq, y hacia abajo, ángulo
    CW), con el jitter medido en el lab (σ=30mm, 2°).
  - EMPUJA POSE|x|y|θ a cada robot ~20 Hz sin que la pidan, como sendPositions()
    de la base real. Ocluida, calla en ambos caminos.
  - Rebroadcast de LEADER_POSITION y OPINION a todos los robots (como el broadcast UDP).
  - Imprime todo DEBUG/STATUS que envían los robots.
  - Log periódico de poses reales: línea "POS|id|x|y|θ" cada 2 s.

Consola: mandale UDP a 127.0.0.1:6060 con el formato del lab, p. ej.:
    echo -n "1.POSITIONGT|1800|1000" | nc -u -w0 127.0.0.1 6060
    echo -n "CONGREGATION.1"         | nc -u -w0 127.0.0.1 6060   (líder = 1)
    echo -n "OCCLUDE.10"             | nc -u -w0 127.0.0.1 6060   (cámara ciega 10s)
    echo -n "BROADCAST.EKF_NAV|1"    | nc -u -w0 127.0.0.1 6060

MODO SOLO-CÁMARA (base real conectada): si al arrancar el puerto 6060 ya está
tomado por AttaBot_Base.py --sim, este supervisor deja de hacer de base y se
vuelve solo la cámara: emite CAM|id,x,y,ang;... (con jitter por robot) a
127.0.0.1:6055 y atiende OCCLUDE/COLOR_QUERY en :6059. Los robots hablan
directo con la base real. Orden de arranque: base primero, Webots después.
"""

import json
import math
import os
import random
import socket
import sys

from controller import Supervisor

# Arena (m, Webots, centrada en el origen). Es solo el DEFAULT: al arrancar se
# lee del piso del mundo (Solid "floor"), porque cambia por escenario — lab
# 2.4×1.75, simulación grande de 10 robots 3.8×2.8.
ARENA_W, ARENA_H = 2.4, 1.55
# Temblor de la pose con el robot quieto, medido en los PositionLogs del lab
# (803 ventanas de 60 cuadros, 2026-12-22): mediana 6.8 mm por eje y 0.25°, con
# correlación 0.17 a 0.11 s, y saltos de más de 60 mm en ~0.35 % de los cuadros.
# Antes era ruido blanco de 30 mm y 2°, y el filtro de poses del firmware
# rechazaba muchas más que en el lab.
NOISE_POS, NOISE_ANG = 6.8, 0.25         # mm por eje, grados
NOISE_TAU = 0.063                        # s — correlación entre cuadros
OUTLIER_P = 0.0035                       # por cuadro
OUTLIER_MM = (60.0, 150.0)

# Modo SOLO-CÁMARA (base real corriendo AttaBot_Base.py --sim en :6060):
VISION_FEED = ('127.0.0.1', 6055)     # adónde va el feed CAM|id,x,y,ang;...
CONTROL_PORT = 6059                   # donde este supervisor recibe OCCLUDE/COLOR_QUERY
CAM_INTERVAL = 0.05                   # s entre frames del feed (≈ la C920 del lab)
POSE_INTERVAL = 0.05                  # s entre POSE empujadas (un cuadro de cámara)
# Marcadores de las esquinas de la arena, como los impresos del lab: la base real
# saca de ellos la cerca virtual. Tienen que ser los de corner_markers_mm en
# configSystem.json. El de referencia (0) es el origen, (0, 0); los otros tres van
# a ESQUINA_MM de las paredes, como quedan los impresos pegados en las esquinas.
ESQUINAS = ('8', '9', '12')
ESQUINA_MM = 80.0
ESQUINA_SIGMA_MM = 5.0                # temblor de un marcador quieto en el piso

# Jitter POR ROBOT: la marca de cada robot real es distinta (robot_profiles.json)
try:
    with open(os.path.join(os.path.dirname(__file__), '..', '..',
                           'robot_profiles.json')) as f:
        PROFILES = json.load(f)
except (FileNotFoundError, json.JSONDecodeError):
    PROFILES = {}


_ruido = {}   # rid → (t, [nx, ny, na], [sx, sy]) del último cuadro


def pose_vista(rid, now, x, y, ang):
    """La pose que ve la cámara: verdadera + temblor correlado + algún salto.

    Las llamadas dentro de un mismo cuadro devuelven el mismo temblor.
    """
    p = PROFILES.get(rid, {})
    sp = p.get('aruco_pos_sigma', NOISE_POS)
    sa = p.get('aruco_ang_sigma', NOISE_ANG)
    t, n, salto = _ruido.get(rid, (-1e9, [0.0] * 3, [0.0] * 2))
    if now - t >= POSE_INTERVAL * 0.9:
        rho = math.exp(-(now - t) / NOISE_TAU)
        k = math.sqrt(1 - rho * rho)
        n = [rho * v + k * random.gauss(0, s) for v, s in zip(n, (sp, sp, sa))]
        salto = [0.0, 0.0]
        if random.random() < OUTLIER_P:
            d, th = random.uniform(*OUTLIER_MM), random.uniform(0, 2 * math.pi)
            salto = [d * math.cos(th), d * math.sin(th)]
        _ruido[rid] = (now, n, salto)
    return x + n[0] + salto[0], y + n[1] + salto[1], (ang + n[2]) % 360


sup = Supervisor()
dt = int(sup.getBasicTimeStep()) * 2

# ── Descubrir los AttaBots del mundo ─────────────────────────────────────────
robots = {}   # id (str) → node
objects = []  # (color, node) — objetos consultables por COLOR_QUERY
COLOR_BY_NAME = {'obstacle box': 'café', 'target rojo': 'rojo',
                 'target verde': 'verde', 'target azul': 'azul'}
children = sup.getRoot().getField('children')
for i in range(children.getCount()):
    node = children.getMFNode(i)
    if node.getTypeName() == 'AttaBot':
        rid = node.getField('customData').getSFString()
        robots[rid] = node
    elif node.getTypeName() == 'Solid':
        name = node.getField('name').getSFString()
        if name == 'floor':
            # El piso ES la arena: de ahí sale la conversión Webots↔cámara.
            try:
                size = (node.getField('boundingObject').getSFNode()
                        .getField('size').getSFVec3f())
                ARENA_W, ARENA_H = size[0], size[1]
            except (AttributeError, TypeError):
                print('[base] ⚠ no pude leer el tamaño del piso; uso el default')
        for prefix, color in COLOR_BY_NAME.items():
            if name.startswith(prefix):
                objects.append((color, node))
print(f'[base] robots detectados: {sorted(robots)} · '
      f'objetos: {[c for c, _ in objects]} · '
      f'arena {ARENA_W:.2f}×{ARENA_H:.2f}m')


# Traza de posición VERDADERA (sin el ruido ArUco). El PositionLog que consume
# analyze_logs.py lleva jitter de sigma=30mm a propósito, así que no sirve para
# preguntar si un robot tocó un obstáculo: sobre miles de muestras el mínimo
# siempre cae en la cola negativa. Con esto la pregunta "¿cruzó navegando o
# empujando?" se contesta con datos exactos.
GT_PATH = os.environ.get('SIM_GT_LOG')
gt_file = None
if GT_PATH:
    try:
        os.makedirs(os.path.dirname(GT_PATH), exist_ok=True)
        gt_file = open(GT_PATH, 'w', buffering=1)
        gt_file.write('t,robot,x,y,angle\n')
    except OSError as e:
        # Webots corre en el sandbox de flatpak: fuera de él la ruta no existe.
        # La traza es diagnóstico, nunca debe tumbar la corrida.
        print(f'[base] sin traza GT ({e})')


def camera_pose(node):
    """Pose real Webots → marco de cámara del lab (mm, grados CW, y abajo)."""
    px, py, _ = node.getPosition()
    R = node.getOrientation()
    phi = math.atan2(R[3], R[0])            # yaw mundo (CCW+)
    x = (px + ARENA_W / 2) * 1000
    y = (ARENA_H / 2 - py) * 1000
    ang = (-math.degrees(phi)) % 360
    return x, y, ang


camera_only = False
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    sock.bind(('127.0.0.1', 6060))
except OSError:
    # 6060 ocupado: o es la base REAL (--sim) o es otro Webots colgado.
    # La base real NO usa SO_REUSEPORT en sim, así que este fallback es fiable.
    try:
        sock.bind(('127.0.0.1', CONTROL_PORT))
        camera_only = True
        print(f'[base] 6060 en uso → base REAL detectada. Modo SOLO-CÁMARA: '
              f'feed CAM → :{VISION_FEED[1]}, control en :{CONTROL_PORT}')
    except OSError:
        sys.exit('[base] puertos 6060 y 6059 ocupados — ¿hay OTRO Webots abierto '
                 'con este mundo? Cerralo (flatpak kill com.cyberbotics.webots) '
                 'y hacé Reset (⏮).')
sock.setblocking(False)

occluded_until = 0.0
last_pos_log = 0.0
last_cam_feed = 0.0
last_pose_push = 0.0

# ── Grabación de video (ATTABOT_MOVIE=/ruta/salida.mp4) ──────────────────────
# Video nativo de Webots: graba la vista 3D, sin depender del compositor. Pide
# render, así que Webots NO puede correr con --no-rendering. Se cierra con
# MOVIE_STOP (el archivo queda corrupto si matás Webots grabando).
MOVIE_PATH = os.environ.get('ATTABOT_MOVIE')
# ATTABOT_MOVIE_ACCEL=4 graba a 4× (una búsqueda de 4 min queda en 1 min).
MOVIE_ACCEL = int(os.environ.get('ATTABOT_MOVIE_ACCEL', '1'))
# ATTABOT_MOVIE_SIZE=1920x1080 para tomas de detalle (por defecto 1280x720).
MOVIE_W, MOVIE_H = (int(v) for v in
                    os.environ.get('ATTABOT_MOVIE_SIZE', '1280x720').split('x'))
movie_stopping = False
if MOVIE_PATH:
    sup.movieStartRecording(MOVIE_PATH, MOVIE_W, MOVIE_H, 0, 90, MOVIE_ACCEL, False)
    print(f'[base] grabando video → {MOVIE_PATH}')


def robot_addr(rid):
    return ('127.0.0.1', 6060 + int(rid))


def rid_from_port(port):
    rid = str(port - 6060)
    return rid if rid in robots else None


def query_color(rid):
    """APDS virtual: color del objeto a <250mm y ±45° del frente del robot."""
    x, y, ang = camera_pose(robots[rid])
    best, best_d = 'nada', 1e9
    for color, node in objects:
        ox, oy, _ = camera_pose(node)
        d = math.hypot(ox - x, oy - y)
        if d > 250 or d >= best_d:
            continue
        to_obj = math.degrees(math.atan2(oy - y, ox - x)) % 360
        diff = abs(((to_obj - ang) + 180) % 360 - 180)
        if diff < 45:
            best, best_d = color, d
    if best == 'nada' and min(x, y, ARENA_W * 1000 - x, ARENA_H * 1000 - y) < 220:
        best = 'pared'
    return best


def stop_movie():
    """Cierra el video en curso; el archivo recién sirve cuando movieIsReady()."""
    global movie_stopping
    if MOVIE_PATH and not movie_stopping:
        sup.movieStopRecording()
        movie_stopping = True
        print('[base] cerrando video…')


# Rótulos del video. ATTABOT_LABEL_Y = altura de la primera línea (fracción del
# cuadro, 0 arriba); el grabador de escenarios deja una franja abajo para el
# texto. ATTABOT_ROBOT_TAGS=1 dibuja el número de cada robot encima de él.
LABEL_Y0 = float(os.environ.get('ATTABOT_LABEL_Y', '0.015'))
ROBOT_TAGS = os.environ.get('ATTABOT_ROBOT_TAGS') == '1'
TAG_ID0 = 20                     # ids de rótulo de los números de robot


def show_label(spec):
    """LABEL.<n>|<texto>: texto sobreimpreso en la vista (y en el video), una
    línea por n hacia abajo desde LABEL_Y0. Sin texto la borra. Sirve para que
    un video muestre la orden que lo produjo."""
    n, _, texto = spec.partition('|')
    sup.setLabel(int(n), texto, 0.015, LABEL_Y0 + 0.055 * int(n), 0.07,
                 0x101820, 0.0, 'Arial')


def tag_robots():
    """Número de cada robot encima de él en el video. Supone la vista cenital
    que pone grabar_clips.encuadrar (sin perspectiva útil: x a la derecha, y del
    mundo hacia arriba) y la proyecta con la posición y el FOV horizontal del
    Viewpoint; el cuadro del video es 1280×720."""
    vp = next((children.getMFNode(i) for i in range(children.getCount())
               if children.getMFNode(i).getTypeName() == 'Viewpoint'), None)
    if vp is None:
        return
    vx, vy, vz = vp.getField('position').getSFVec3f()
    fov = vp.getField('fieldOfView').getSFFloat()
    k = 640.0 / (vz * math.tan(fov / 2))          # px por metro en el piso
    for rid, node in robots.items():
        px, py, _ = node.getPosition()
        u = (640 + (px - vx) * k + 14) / 1280
        v = (360 - (py - vy) * k - 34) / 720
        sup.setLabel(TAG_ID0 + int(rid), rid, u, v, 0.06, 0x101820, 0.0, 'Arial')


def handle_control(msg):
    """Modo solo-cámara: comandos de la base real (OCCLUDE.n, COLOR_QUERY.rid,
    LABEL.n|texto)."""
    global occluded_until
    target, _, instruction = msg.partition('.')
    if target == 'LABEL':
        show_label(instruction)
    elif target == 'OCCLUDE':
        occluded_until = sup.getTime() + float(instruction)
        print(f'[base] cámara OCLUIDA por {instruction}s')
    elif target == 'MOVIE_STOP':
        stop_movie()
    elif target == 'COLOR_QUERY':
        rid = instruction.strip()
        if rid in robots:
            sock.sendto(f'COLOR_RESPONSE|{query_color(rid)}'.encode(),
                        robot_addr(rid))
    else:
        print(f'[base] (solo-cámara) comando ignorado: {msg}')


def handle_console(msg):
    global occluded_until
    target, _, instruction = msg.partition('.')
    if target == 'OCCLUDE':
        occluded_until = sup.getTime() + float(instruction)
        print(f'[base] cámara OCLUIDA por {instruction}s')
    elif target == 'MOVIE_STOP':
        stop_movie()
    elif target == 'CONGREGATION':
        leader = instruction.strip()
        followers = sorted(r for r in robots if r != leader)
        sock.sendto(f'CONGREGATION|{leader}|0|{len(followers)}'.encode(),
                    robot_addr(leader))
        for idx, rid in enumerate(followers):
            sock.sendto(f'CONGREGATION|{leader}|{idx}|{len(followers)}'.encode(),
                        robot_addr(rid))
        print(f'[base] congregación: líder {leader}, {len(followers)} seguidor(es)')
    elif target == 'BROADCAST':
        for rid in robots:
            sock.sendto(instruction.encode(), robot_addr(rid))
    elif target in robots:
        sock.sendto(instruction.encode(), robot_addr(target))
    else:
        print(f'[base] comando no reconocido: {msg}')


while sup.step(dt) != -1:
    now = sup.getTime()

    if ROBOT_TAGS:
        tag_robots()

    if occluded_until and now >= occluded_until:
        occluded_until = 0.0
        print(f'[base] cámara RESTAURADA (t={now:.1f}s)')

    if movie_stopping:
        if sup.movieFailed():
            print('[base] ✗ VIDEO FALLÓ (¿Webots sin render?)')
            movie_stopping = False
        elif sup.movieIsReady():
            print(f'[base] ✓ VIDEO LISTO: {MOVIE_PATH}')
            movie_stopping = False

    # Log periódico de poses reales (para métricas/validación externa)
    if now - last_pos_log >= 0.5:
        last_pos_log = now
        for rid, node in sorted(robots.items()):
            x, y, ang = camera_pose(node)
            print(f'POS|{rid}|{x:.1f}|{y:.1f}|{ang:.1f}')

    # POSE EMPUJADA a todos los robots, como sendPositions() de la base real: el
    # robot no la pide, llega sola con cada cuadro. Es lo que mantiene corregido
    # el EKF entre un REQUEST_POSITION y el siguiente (15-23 s medidos en el
    # lab). Ocluida = la base calla, igual que con REQUEST_POSITION.
    # En modo solo-cámara NO va: de eso se encarga la base real.
    if not camera_only and now - last_pose_push >= POSE_INTERVAL \
            and now >= occluded_until:
        last_pose_push = now
        for rid, node in robots.items():
            x, y, ang = pose_vista(rid, now, *camera_pose(node))
            sock.sendto(f'POSE|{x:.1f}|{y:.1f}|{ang:.1f}'.encode(), robot_addr(rid))

    # Feed de visión a la base real (modo solo-cámara): detecciones con el
    # jitter de cada marca. Ocluida = frame sin markers, como taparle el lente.
    if camera_only and now - last_cam_feed >= CAM_INTERVAL:
        last_cam_feed = now
        if now < occluded_until:
            payload = 'CAM|'
        else:
            items = []
            for rid, node in sorted(robots.items()):
                x, y, ang = camera_pose(node)
                if gt_file is not None:
                    gt_file.write(f'{sup.getTime():.2f},{rid},'
                                  f'{x:.1f},{y:.1f},{ang:.1f}\n')
                x, y, ang = pose_vista(rid, now, x, y, ang)
                items.append(f'{rid},{x:.1f},{y:.1f},{ang:.1f}')
            w, h = ARENA_W * 1000, ARENA_H * 1000
            lejos = (w - ESQUINA_MM, ESQUINA_MM), (ESQUINA_MM, h - ESQUINA_MM), \
                    (w - ESQUINA_MM, h - ESQUINA_MM)
            for mid, (ex, ey) in zip(ESQUINAS, lejos):
                items.append(f'esquina:{mid},{ex + random.gauss(0, ESQUINA_SIGMA_MM):.1f},'
                             f'{ey + random.gauss(0, ESQUINA_SIGMA_MM):.1f},0.0')
            payload = 'CAM|' + ';'.join(items)
        sock.sendto(payload.encode(), VISION_FEED)

    try:
        while True:
            data, addr = sock.recvfrom(512)
            msg = data.decode().strip()

            if camera_only:
                # Los robots hablan directo con la base real; aquí solo llega
                # control (OCCLUDE/COLOR_QUERY reenviado por la base)
                handle_control(msg)
                continue

            sender = rid_from_port(addr[1])

            if sender is None:
                handle_console(msg)
            elif msg == 'REQUEST_POSITION':
                if now < occluded_until:
                    continue                     # la base calla si no "ve"
                x, y, ang = pose_vista(sender, now, *camera_pose(robots[sender]))
                sock.sendto(f'POSITION_RESPONSE|{x:.1f}|{y:.1f}|{ang:.1f}'.encode(),
                            addr)
            elif msg == 'COLOR_QUERY':
                sock.sendto(f'COLOR_RESPONSE|{query_color(sender)}'.encode(), addr)
            elif msg.startswith(('LEADER_POSITION', 'OPINION')):
                # Broadcasts entre robots: acá no hay broadcast UDP, así que
                # la base los reenvía a todos menos al que lo mandó.
                for rid in robots:
                    if rid != sender:
                        sock.sendto(msg.encode(), robot_addr(rid))
            else:
                print(f'[{sender}] {msg}')
    except BlockingIOError:
        pass
