"""
attabot_real.py — el firmware REAL del AttaBot dentro de Webots
================================================================
Con ATTABOT_REAL=1 los robots no corren la réplica en Python de
attabot_firmware.py sino el firmware del repositorio, compilado para la PC con
firmware_real/compilar.sh. Lo que cambie allá se prueba acá recompilando, sin
portar nada a mano.

Este controlador es el "cuerpo": en cada paso le pasa al firmware los sensores
de Webots y le aplica a las ruedas la velocidad que pide. También hace de red:
en el lab cada robot tiene su IP y todos usan el puerto 6060; acá todos son
127.0.0.1 y cambia el puerto (6060 + id), así que traduce entre los dos.

Qué NO reproduce: el tiempo que tarda de verdad el lazo del ESP32 (acá una
vuelta dura 1 ms), los cuelgues del I2C y la pérdida de paquetes. La proximidad
del APDS y los colores son aproximados (ver PROX_K y RGBC). Los comandos
propios de la réplica (NAV_CONFIG|AVOID, IR_RANGE, PROP) acá no existen.
"""

import math
import os
import socket
import subprocess
import sys

from controller import Robot

AQUI = os.path.dirname(os.path.abspath(__file__))
BINARIO = os.path.join(os.environ.get('ATTABOT_OUT') or
                       os.path.join(AQUI, '..', '..', '..', 'firmware_real', 'build'),
                       'robot_webots')

WHEEL_RADIUS_MM = 22.25
IR_LATERAL_M = 0.20       # alcance de los HW-488, el mismo de la réplica
# Proximidad del APDS ~ PROX_K / cm². Sin medir: 180 (searchProxNear) a 3 cm y
# más de 2 (el umbral de obstáculo) hasta ~23 cm.
PROX_K = 1620.0
COLOR_CERCA_M = 0.12      # desde dónde se consulta el color al supervisor
COLOR_CADA_S = 0.25
RGBC = {'rojo': (300, 100, 100, 500), 'verde': (100, 300, 100, 500),
        'azul': (100, 100, 300, 500)}
RGBC_NEUTRO = (150, 150, 150, 450)

PUERTO_BASE = 6060
MAX_ROBOTS = 20
RED = '192.168.0.'
IP_BASE = RED + '100'
IP_TODOS = RED + '255'
# La Base y base_camera ya reenvían estos a los demás robots (en localhost no
# hay broadcast): mandarlos también directo los duplicaría.
LOS_REENVIA_LA_BASE = ('LEADER_POSITION', 'OPINION')


def ip_de_puerto(puerto):
    n = puerto - PUERTO_BASE
    return f'{RED}{10 + n}' if 1 <= n <= MAX_ROBOTS else IP_BASE


def puertos_de_ip(ip, texto, propio):
    """Puertos locales a los que va un datagrama del robot."""
    if ip == IP_BASE:
        return [PUERTO_BASE]
    if ip == IP_TODOS:
        if texto.startswith(LOS_REENVIA_LA_BASE):
            return [PUERTO_BASE]
        return [PUERTO_BASE] + [PUERTO_BASE + n for n in range(1, MAX_ROBOTS + 1)
                                if PUERTO_BASE + n != propio]
    n = int(ip.rsplit('.', 1)[1]) - 10
    return [PUERTO_BASE + n] if ip.startswith(RED) and 1 <= n <= MAX_ROBOTS else []


def proximidad(metros):
    cm = max(metros * 100.0, 0.1)
    return min(255, int(PROX_K / (cm * cm)))


class AttabotReal:
    def __init__(self, perfil):
        self.robot = Robot()
        self.dt = int(self.robot.getBasicTimeStep())
        self.id = self.robot.getCustomData() or '1'
        self.name = self.robot.getName()
        self.puerto = PUERTO_BASE + int(self.id)
        self.perfil = perfil(self.id)
        self.motores = [self.robot.getDevice(f'{lado} wheel motor')
                        for lado in ('left', 'right')]
        for m in self.motores:
            m.setPosition(float('inf'))
            m.setVelocity(0)
        self.encoders = [self.robot.getDevice(f'{lado} wheel sensor')
                         for lado in ('left', 'right')]
        self.gyro = self.robot.getDevice('gyro')
        self.irs = {k: self.robot.getDevice(f'ir {k}')
                    for k in ('front', 'left', 'right')}
        for d in [*self.encoders, self.gyro, *self.irs.values()]:
            d.enable(self.dt)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(('127.0.0.1', self.puerto))
        except OSError:
            sys.exit(f'[{self.name}] puerto {self.puerto} ocupado — ¿hay OTRO '
                     'Webots abierto con este mundo?')
        self.sock.setblocking(False)

        self.rumbo = 0.0
        self.color = RGBC_NEUTRO
        self.ultima_consulta = -1e9
        if not os.path.exists(BINARIO):
            sys.exit('Falta el firmware compilado: correr firmware_real/compilar.sh')
        semilla = int(os.environ.get('ATTABOT_SEED', '1')) * 1000 + int(self.id)
        b = self.perfil['motor_bias']
        self.fw = subprocess.Popen([BINARIO, str(semilla), str(b), str(1 / b)],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   text=True)

    def al_firmware(self, linea):
        self.fw.stdin.write(linea + '\n')

    def recibir(self, ip, texto):
        self.al_firmware(f'U {ip} {texto}')

    def leer_red(self):
        while True:
            try:
                data, (_, puerto) = self.sock.recvfrom(1024)
            except BlockingIOError:
                return
            texto = data.decode(errors='replace').strip().replace('\n', ' ')
            if texto.startswith('COLOR_RESPONSE|'):
                self.color = RGBC.get(texto.split('|')[1], RGBC_NEUTRO)
                continue
            # La Base en --sim manda su broadcast de localhost, que acá no sirve.
            if texto.startswith('CONFIG|START'):
                texto = f'CONFIG|START|{IP_TODOS}'
            if texto:
                self.recibir(ip_de_puerto(puerto), texto)

    def enviar(self, ip, texto):
        if 'DEBUG' in texto[:6]:
            print(texto)
        for puerto in puertos_de_ip(ip, texto, self.puerto):
            self.sock.sendto(texto.encode(), ('127.0.0.1', puerto))

    def velocidades(self):
        """Lo que mandó el firmware en la ventana, hasta sus velocidades."""
        for linea in self.fw.stdout:
            tipo, resto = linea[0], linea[2:].rstrip('\n')
            if tipo == 'M':
                return [float(v) for v in resto.split()]
            ip, _, texto = resto.partition(' ')
            self.enviar(ip, texto)
        sys.exit(f'[{self.name}] el firmware terminó (código {self.fw.wait()})')

    def sensores(self):
        # CCW del mundo → CW de la cámara, que es el signo del yaw del firmware.
        self.rumbo -= (math.degrees(self.gyro.getValues()[2]) * self.dt / 1000.0
                       * self.perfil['gyro_scale'] * self.perfil['yaw_scale_cal'])
        izq, der = (e.getValue() * WHEEL_RADIUS_MM * self.perfil['enc_scale']
                    for e in self.encoders)
        d = {k: s.getValue() for k, s in self.irs.items()}
        t = self.robot.getTime()
        if d['front'] < COLOR_CERCA_M:
            if t - self.ultima_consulta >= COLOR_CADA_S:
                self.ultima_consulta = t
                self.sock.sendto(b'COLOR_QUERY', ('127.0.0.1', PUERTO_BASE))
        else:
            self.color = RGBC_NEUTRO
        self.al_firmware(
            f"S {self.dt} {self.rumbo:.4f} {izq:.4f} {der:.4f} "
            f"{proximidad(d['front'])} {int(d['left'] < IR_LATERAL_M)} "
            f"{int(d['right'] < IR_LATERAL_M)} " + ' '.join(map(str, self.color)))
        self.fw.stdin.flush()

    def run(self):
        self.velocidades()              # el primer M, antes de arrancar
        # Sin la Base real nadie registra a los robots: hacerlo acá, como ella.
        self.recibir(IP_BASE, f'CONFIG|{self.id}')
        self.recibir(IP_BASE, f'CONFIG|START|{IP_TODOS}')
        listo = f'DEBUG: -1, ID: {self.id}, {self.name} listo en puerto {self.puerto}'
        print(listo + ' (firmware real)')
        self.sock.sendto(listo.encode(), ('127.0.0.1', PUERTO_BASE))
        presentado = False
        while self.robot.step(self.dt) != -1:
            # Otra vez cuando ya arrancaron todos: así cada uno anota la IP de
            # los demás (OBSTACLE_DETECTED contesta directo).
            if not presentado and self.robot.getTime() > 10:
                presentado = True
                self.recibir(IP_BASE, f'CONFIG|{self.id}')
            self.leer_red()
            self.sensores()
            for motor, mm_s in zip(self.motores, self.velocidades()):
                motor.setVelocity(max(-25.0, min(25.0, mm_s / WHEEL_RADIUS_MM)))
        self.fw.stdin.close()
        self.fw.wait(timeout=5)
