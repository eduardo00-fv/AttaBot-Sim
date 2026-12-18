#!/usr/bin/env python3
"""Graba un clip de Webots por comando, para tener referencia visual.

Por cada clip: lanza Webots con ATTABOT_MOVIE, espera a que arranquen los
controllers, manda los comandos por la consola de base_camera (:6060), deja
correr, cierra el video con MOVIE_STOP y mata Webots.

El video nativo de Webots necesita RENDER, así que acá no se puede usar
--no-rendering (a diferencia de las pruebas de protocolo).

Uso:  python3 grabar.py [nombre_del_clip ...]      (sin args = todos)
"""
import os
import math
import re
import shutil
import socket
import subprocess
import sys
import time

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HERE = os.path.dirname(os.path.abspath(__file__))
# OJO: Webots corre en el sandbox de flatpak con acceso SOLO a home. Si el
# destino cae fuera (p.ej. /tmp), movieIsReady() igual dice «VIDEO LISTO» pero
# el archivo no aparece en ningún lado. Por eso los clips van a videos/ del
# repo del simulador, que ya está en .gitignore.
OUTDIR = os.path.join(SIM, 'videos', 'comandos')
WORLD_1 = os.path.join(SIM, 'webots/worlds/attabot.wbt')          # 4 robots
CONSOLE = ('127.0.0.1', 6060)

# (nombre, mundo, [(espera_s, comando)], segundos_extra_de_grabacion)
CLIPS = [
    ('MOVE', WORLD_1, [(1.0, '1.MOVE|500')], 6),
    ('TURN', WORLD_1, [(1.0, '1.TURN|90')], 7),
    ('WAIT', WORLD_1, [(1.0, '1.MOVE|300'), (0.0, '1.WAIT|4'),
                       (0.0, '1.MOVE|300')], 14),
    ('RANDOMW', WORLD_1, [(1.0, '1.RANDOMW|25')], 27),
    ('GT', WORLD_1, [(1.0, '1.POSITIONGT|1800|1000')], 30),
    ('ABORT_NAV', WORLD_1, [(1.0, '1.POSITIONGT|1800|1000'),
                            (8.0, '1.ABORT_NAV')], 6),
    ('CONGREGATION', WORLD_1, [(1.0, 'CONGREGATION.1')], 45),

    # Par comparativo del enmascarado. El robot 1 arranca en cámara (300,300) y
    # la "obstacle box 3" está en (1600,300): un GT a (1900,300) lo manda de
    # frente contra ella, así que la evasión es DETERMINISTA. La primera versión
    # de este clip usaba RANDOMW y salió inservible — la caminata no se cruzó
    # con nada y el video mostraba la máscara aplicada pero ningún efecto.
    #   EVASION      → sensores sanos: detecta y rodea.
    #   SENSOR_MASK  → los TRES canales enmascarados: ciego, embiste la caja.
    #
    # Se enmascaran los tres a propósito. Con solo el central (C) el clip sale
    # idéntico al de evasión: la caja es ancha y los IR laterales la siguen
    # viendo, así que el robot evade igual. La máscara funciona —`read_ir`
    # devuelve el canal libre— pero con esa geometría no se ve.
    ('EVASION', WORLD_1, [(1.0, '1.POSITIONGT|1900|300')], 32),
    ('SENSOR_MASK', WORLD_1, [(1.0, '1.SENSOR_MASK|L|1'),
                              (0.2, '1.SENSOR_MASK|C|1'),
                              (0.2, '1.SENSOR_MASK|R|1'),
                              (0.5, '1.POSITIONGT|1900|300')], 32),
]


# Cámara cenital centrada en la arena. El Viewpoint que traen los mundos es una
# vista oblicua desde fuera que NO encuadra el escenario: los clips salían con
# los robots fuera de cuadro o diminutos. Cenital además se parece a lo que ve
# la cámara ArUco del lab, así que el video y los logs se leen igual.
# La orientación es la composición de DOS giros de 90°, no uno solo:
#   Ry(90°) pone la vista recta hacia abajo — sin esto la cámara mira al
#           horizonte y el cuadro sale todo azul de cielo.
#   Rz(90°) hace el roll para que el lado LARGO de la arena caiga en el
#           horizontal del video. Con solo Ry la arena salía de pie y recortada
#           arriba y abajo.
# Compuestas dan 120° sobre (-1,1,1)/√3.
#
# La altura Z se calcula para los DOS lados y se toma el que obliga a subir más.
# OJO: el fieldOfView de Webots es el HORIZONTAL (0.785 rad por defecto), no el
# vertical — calcularlo como si fuera vertical dejaba la arena recortada por los
# costados. El vertical sale del horizontal por la relación de aspecto del video.
VIEWPOINT_RX = re.compile(r'Viewpoint\s*\{[^}]*\}', re.S)
FOV_H = 0.785398
ASPECTO = 720 / 1280        # el que usa movieStartRecording en base_camera.py


def viewpoint_cenital(ancho_m, alto_m, margen=1.15):
    t = math.tan(FOV_H / 2)
    z = max(ancho_m / 2 / t,                  # limita el ancho
            alto_m / 2 / (t * ASPECTO))       # limita el alto
    return (f'Viewpoint {{\n  orientation -0.5774 0.5774 0.5774 2.0944\n'
            f'  position 0 0 {z * margen:.2f}\n}}')


def encuadrar(mundo):
    """Reemplaza el Viewpoint del mundo por uno cenital. Devuelve el texto
    original para poder restaurarlo: el mundo es del usuario, el encuadre es
    solo para grabar."""
    with open(mundo) as f:
        original = f.read()
    m = re.search(r'floor[^}]*?size\s+([\d.]+)\s+([\d.]+)', original, re.S)
    ancho, alto = (float(m.group(1)), float(m.group(2))) if m else (2.4, 1.55)
    nuevo = VIEWPOINT_RX.sub(viewpoint_cenital(ancho, alto), original, count=1)
    with open(mundo, 'w') as f:
        f.write(nuevo)
    return original


def esperar(log, patron, timeout):
    """Espera a que aparezca `patron` en el log de Webots."""
    t0 = time.time()
    rx = re.compile(patron)
    while time.time() - t0 < timeout:
        try:
            with open(log, errors='replace') as f:
                if rx.search(f.read()):
                    return True
        except FileNotFoundError:
            pass
        time.sleep(0.5)
    return False


def grabar(nombre, mundo, comandos, extra):
    destino = os.path.join(OUTDIR, f'{nombre}.mp4')
    log = os.path.join(OUTDIR, f'{nombre}.log')
    for p in (destino, log):
        if os.path.exists(p):
            os.remove(p)

    env = dict(os.environ, ATTABOT_MOVIE=destino)
    print(f'\n=== {nombre} ===')
    mundo_original = encuadrar(mundo)
    with open(log, 'w') as lf:
        proc = subprocess.Popen(
            ['flatpak', 'run', 'com.cyberbotics.webots', '--batch',
             '--mode=realtime', '--stdout', '--stderr', mundo],
            stdout=lf, stderr=lf, env=env)

    try:
        if not esperar(log, r'robots detectados', 90):
            print('  ✗ Webots no arrancó'); return False
        print('  Webots listo, grabando…')
        time.sleep(1.5)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for espera, cmd in comandos:
            time.sleep(espera)
            s.sendto(cmd.encode(), CONSOLE)
            print(f'    → {cmd}')
        time.sleep(extra)
        s.sendto(b'MOVIE_STOP', CONSOLE)
        ok = esperar(log, r'VIDEO LISTO', 60)
        print('  ✓ video cerrado' if ok else '  ✗ el video no se cerró')
        return ok
    finally:
        # OJO: `pkill -f com.cyberbotics.webots` NO sirve — el propio pkill
        # lleva ese texto en su línea de comando y se mata a sí mismo antes de
        # matar a Webots. Queda la instancia viva reteniendo 6060-6064 y los
        # controllers del clip siguiente mueren con «status: 1».
        with open(mundo, 'w') as f:      # el encuadre no se le deja al usuario
            f.write(mundo_original)
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()
        subprocess.run(['flatpak', 'kill', 'com.cyberbotics.webots'],
                       stderr=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
        # Esperar a que se liberen los puertos antes del próximo clip.
        for _ in range(20):
            time.sleep(1)
            if not puerto_ocupado(6060):
                break


def puerto_ocupado(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(('127.0.0.1', port))
        return False
    except OSError:
        return True
    finally:
        s.close()


def main():
    os.makedirs(OUTDIR, exist_ok=True)
    pedidos = sys.argv[1:]
    sel = [c for c in CLIPS if not pedidos or c[0] in pedidos]
    hechos = []
    for nombre, mundo, cmds, extra in sel:
        if grabar(nombre, mundo, cmds, extra):
            hechos.append(nombre)

    print(f'\n=== {len(hechos)}/{len(sel)} clips ===')
    for n in hechos:
        p = os.path.join(OUTDIR, f'{n}.mp4')
        mb = os.path.getsize(p) / 1e6 if os.path.exists(p) else 0
        print(f'  {n:14s} {mb:5.1f} MB  {p}')


if __name__ == '__main__':
    main()
