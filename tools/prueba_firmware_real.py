#!/usr/bin/env python3
"""
prueba_firmware_real.py — el firmware real manejando los robots en Webots
==========================================================================
Compila el firmware, abre el mundo de 4 robots con ATTABOT_REAL=1 y comprueba,
contra la pose verdadera del supervisor, lo mismo que se hace en el lab: MOVE,
TURN, un GT libre, otro con obstáculos en el camino, y que ABORT_NAV frene.

Uso:  python3 tools/prueba_firmware_real.py
"""
import math
import os
import queue
import re
import socket
import subprocess
import sys
import threading
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(REPO, 'webots', 'worlds', 'attabot.wbt')
LOG = os.path.join(REPO, 'firmware_real', 'build', 'prueba.log')


class Sim:
    def __init__(self, semilla=1, out=''):
        """out: carpeta con otro robot_webots (ver compilar.sh), dentro de $HOME."""
        env = dict(os.environ)
        env.setdefault('XAUTHORITY', os.path.expanduser('~/.Xauthority'))
        env.setdefault('DISPLAY', ':0')
        self.log = open(LOG, 'w')
        self.proc = subprocess.Popen(
            ['flatpak', 'run', '--filesystem=home', '--env=ATTABOT_REAL=1',
             f'--env=ATTABOT_SEED={semilla}', f'--env=ATTABOT_OUT={out}',
             'com.cyberbotics.webots', '--no-rendering', '--batch', '--minimize',
             '--mode=fast', '--stdout', '--stderr', WORLD],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lineas = queue.Queue()
        self.t = 0.0            # s de simulación: el supervisor da la pose cada 0,5
        self.pose = {}
        self.mensajes = []      # (t, texto)
        threading.Thread(target=self._leer, daemon=True).start()

    def _leer(self):
        for linea in self.proc.stdout:
            self.log.write(linea)
            self.lineas.put(linea.strip())
        self.lineas.put(None)

    def manda(self, texto):
        self.log.write(f'>>> {texto}\n')
        self.sock.sendto(texto.encode(), ('127.0.0.1', 6060))

    def hasta(self, listo, tope_s, real_s=120):
        """Avanza hasta que listo() o pasen tope_s de simulación."""
        fin, limite = self.t + tope_s, time.time() + real_s
        while self.t < fin and time.time() < limite:
            try:
                linea = self.lineas.get(timeout=5)
            except queue.Empty:
                continue
            if linea is None:
                raise SystemExit(f'Webots se cerró; ver {LOG}')
            m = re.match(r'POS\|(\d+)\|(.+)\|(.+)\|(.+)', linea)
            if m:
                self.pose[m[1]] = tuple(float(v) for v in m.groups()[1:])
                self.t += 0.5 if m[1] == '1' else 0
            else:
                self.mensajes.append((self.t, linea))
            if listo():
                return True
        return False

    def espera(self, s):
        self.hasta(lambda: False, s)

    def dijo(self, texto, desde=0):
        return any(texto in m for _, m in self.mensajes[desde:])

    def cerrar(self):
        self.proc.terminate()
        # terminate() no llega al Webots de adentro del flatpak.
        subprocess.run(['flatpak', 'kill', 'com.cyberbotics.webots'],
                       stderr=subprocess.DEVNULL)
        self.log.close()


def main():
    if 'webots' in subprocess.run(['flatpak', 'ps', '--columns=application'],
                                  capture_output=True, text=True).stdout.lower():
        raise SystemExit('Ya hay un Webots abierto: cerralo antes de correr esto')
    subprocess.run([os.path.join(REPO, 'firmware_real', 'compilar.sh')], check=True)
    fallos = 0

    def revisa(nombre, bien, detalle):
        nonlocal fallos
        fallos += not bien
        print(f'{"bien " if bien else "FALLA"}  {nombre}: {detalle}', flush=True)

    s = Sim()
    try:
        ok = s.hasta(lambda: sum(m.startswith('DEBUG') and 'listo en puerto' in m
                                 for _, m in s.mensajes) == 4, 60)
        revisa('arranque', ok, 'cuatro robots con el firmware real')
        if not ok:
            return 1
        s.espera(12)

        x0, y0, a0 = s.pose['1']
        s.manda('1.MOVE|400')
        s.espera(12)
        x, y, a = s.pose['1']
        revisa('MOVE|400', abs(math.hypot(x - x0, y - y0) - 400) < 25,
               f'{math.hypot(x - x0, y - y0):.0f} mm, rumbo {(a - a0 + 180) % 360 - 180:+.1f}°')

        s.manda('1.TURN|90')
        s.espera(10)
        giro = (s.pose['1'][2] - a + 180) % 360 - 180
        revisa('TURN|90', abs(giro - 90) < 5, f'{giro:.1f}°')

        # El primero va libre; el segundo tiene una caja justo en la recta.
        for nombre, meta, tope in (('GT libre', (400, 300), 60),
                                   ('GT con obstáculos', (1800, 1000), 90)):
            n, t0 = len(s.mensajes), s.t
            s.manda('1.CONFIG|DEBUG|1')
            s.manda(f'1.GT|{meta[0]}|{meta[1]}')
            llego = s.hasta(lambda: s.dijo('NAV: llegó', n), tope)
            d = math.dist(s.pose['1'][:2], meta)
            colas = [int(m[1]) for _, l in s.mensajes[n:]
                     if (m := re.search(r'^\[1\].*READ:.*quedan (\d+)', l))]
            revisa(nombre, llego and d < 80,
                   f'{"llegó" if llego else "no llegó"}, a {d:.0f} mm, '
                   f'{s.t - t0:.0f} s, '
                   f'{sum("Evasión: pat" in l and l.startswith("[1]") for _, l in s.mensajes[n:])} '
                   f'evasiones, cola máxima {max(colas, default=0)}')
            s.manda('1.CONFIG|DEBUG|0')
            s.manda('1.ABORT_NAV')
            s.espera(2)

        s.manda('1.GT|400|400')
        s.espera(8)
        s.manda('1.ABORT_NAV')
        s.espera(2)
        p = s.pose['1']
        s.espera(6)
        d = math.dist(p[:2], s.pose['1'][:2])
        revisa('ABORT_NAV', d < 5, f'se movió {d:.1f} mm después de frenar')
    finally:
        s.cerrar()
    print(f'{fallos} fallos — registro en {LOG}')
    return 1 if fallos else 0


if __name__ == '__main__':
    sys.exit(main())
