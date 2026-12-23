"""
attabot_firmware.py — "firmware" del AttaBot para Webots
=========================================================
Réplica funcional del firmware ESP32 sobre la física de Webots, hablando el
MISMO protocolo UDP del lab (puerto base 6060; cada robot escucha en 6060+id).

Reusa los ports ya validados de la sim 2D:
  - EKFNav (ReactiveNav con pose externa)  ← sim/ekf_sim.py
  - EKF [x,y,θ]                            ← sim/ekf_sim.py (espejo de utils.h)

Sensores desde la física: encoders = PositionSensor de las ruedas,
gyro = Gyro (se integra a yaw como el DMP), IR = DistanceSensor.

Marco de coordenadas: el "de cámara" del lab (x→ancho, y→abajo, ángulo CW).
La conversión con el mundo Webots ocurre solo en dos puntos:
  - yaw: dθ_cam = −ω_z·dt (el gyro de Webots es CCW+, la cámara CW+)
  - la pose absoluta solo la conoce la base virtual (base_camera.py)

COMANDOS — 38 de los 43 que despacha el firmware (comandos.ino). Las respuestas
usan los MISMOS strings que el robot real, así que las herramientas del lab
(ir_check.py, la consola, el agente) parsean igual la sim que el hardware.

  Movimiento    MOVE|mm · TURN|deg · WAIT|s · RANDOMW|s · MESSAGE_BASE|n
  Navegación    GT (POSITIONGT)|x|y · ABORT_NAV · NAV_CONFIG|… · EKF_NAV|0/1
  Localización  POSITION_RESPONSE|x|y|θ (pull, cuando el robot pregunta)
                POSE|x|y|θ (push de la base ~20 Hz: es lo que mantiene
                corregido el EKF entre una pregunta y la siguiente)
  Enjambre      CONGREGATION|líder|idx|n · CANCEL_CONGREGATION · MEET|x|y[|R]
                LEADER_POSITION|id|x|y|θ · DISPERSE|mm · NEIGHBOR_POSITIONS
                FORMATION|linea/cuna/circulo|líder|idx|n
  Sensores      SENSOR_MASK|L/C/R|0/1 · SENSOR_THRESHOLD|C|n[|SAVE]
                OBSTACLE_DETECTED|id · CLEAR_EVASION · RESET_EVASION
  Sesión        CONFIG|START|bcast · CONFIG|DEBUG|n · RESET
  Consulta      GET_STATUS · GET_YAW · GETPPR · COUNT_MESSAGE
                SEND_COUNT_MESSAGE · SEARCH_OBJECT|color
  Urnas         SAMPLE|A|B[|s] · DECIDE|dmvd/dmmd/dc|A|B[|inicial[|s]]
                CP_CONFIG[|clave|valor] · OPINION|id|x|y|color|q (entre robots,
                vía la base). Sin LED de opinión; RGBC de SAMPLE en 0.
  Calibración   PID|kp|ki|kd[|SAVE] · KFPID|R|H|Q · SETPPR|ppr[|SAVE]

Los de Calibración se aceptan y contestan como el firmware pero NO cambian el
movimiento: la sim usa cinemática ideal, sin lazo PID de rueda ni encoders por
pulsos. Se guardan para que GETPPR y el campo Cal: de GET_STATUS respondan.

NO portados, y por qué:
  CHECK_OBSTACLE  necesita IsRobotObstacle + el estado IDENTIFY_OBSTACLE, que
                  deciden si lo que bloquea es un compañero (esperar) o algo
                  fijo (evadir). Acá los robots ya se ven por IR. OBSTACLE_DETECTED
                  se recibe y se guarda, pero la evasión todavía no se ramifica.
  SELFTEST        diagnóstico de motor/encoder muerto. En una sim ideal siempre
                  pasa, así que no informa nada.
  COLOR_READ      devuelve RGBC crudo del APDS9960; la sim no modela ese sensor
  COLOR_WB        (el color le llega como etiqueta desde el supervisor). Por
  COLOR_K         lo mismo no hay balance de blancos ni umbral k que ajustar.
"""

import json
import math
import os
import random
import socket
import sys

from controller import Robot

sys.path.append(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'sim'))
from ekf_sim import EKF, EKFNav  # noqa: E402
from attabot_sim import normalize_angle, SEGMENT_DISTANCE  # noqa: E402

# ── Constantes físicas (mismas del firmware/PROTO) ───────────────────────────
WHEEL_RADIUS_MM = 22.25
CENTER_TO_WHEEL = 41.5
IR_THRESHOLD_M  = 0.20      # obstáculo si el IR reporta menos de esto

# Escape de deadlock reactivo (port de EvasionTracker del firmware, utils.h:245):
# tras N evasiones consecutivas dentro de la ventana, el rodeo suave no basta
# (obstáculo entre robot y slot, u obstáculo+pared) → maniobra comprometida.
EVADE_MAX       = 3          # evasiones seguidas antes de forzar el escape
EVADE_RESET_MS  = 6000       # ventana: sin evasión por este tiempo → contador a 0
ESCAPE_TURN     = 95.0       # ° del giro de rodeo comprometido
ESCAPE_MOVE     = 300.0      # mm del tramo comprometido (sin interrumpir)
ARENA_W_MM      = 2400.0     # arena (marco cámara) — escape hacia el interior.
ARENA_H_MM      = 1750.0     # Solo el default: la base la manda por
                             # NAV_CONFIG|ARENA|w|h porque cambia por escenario.

# Random walk (RANDOMW|segundos) — tablas EXACTAS de SelectMovementRW del
# firmware (AttaBot.ino:127-128). El protocolo del paper de topología arranca
# cada corrida con 60s de esto, así que la fidelidad acá pesa en los datos.
RW_ANGLES    = (30, 45, 60, 75, 90, 135, 180)   # ° (possibleAngles)
RW_ADVANCES  = (200, 250, 300, 350)             # mm (possibleAdvances)

# Filtro de plausibilidad física de la pose de la cámara (AttaBot.ino:180-200).
# Lo admisible crece con el tiempo desde la última pose ACEPTADA, porque eso es
# lo que el robot tuvo para moverse: lo imposible no es "moverse mucho" sino
# moverse más rápido de lo que la máquina puede. Si lo imposible persiste más de
# POSE_RESYNC_S, el que está mal es el modelo interno (robot movido a mano) y se
# re-sincroniza, para no ignorar a la cámara para siempre.
PLAUSIBLE_SPEED_MMS = 160.0    # mm/s — maxSpeed (~122) + 30%
PLAUSIBLE_TURN_DPS  = 200.0    # °/s
POSE_JITTER_MM      = 60.0     # margen aditivo: a dt corto es el que manda
POSE_JITTER_DEG     = 30.0
POSE_RESYNC_S       = 1.0

# Ventana móvil de SmoothLeaderPose (navegacion.ino:95) y throttle del broadcast
# LEADER_POSITION que hace el líder desde POSE. POSE llega ~20 Hz; difundir a esa
# tasa satura, así que el firmware lo baja a 4 Hz.
LEADER_SMOOTH_N     = 4
LEADER_SMOOTH_RESET = 100.0      # mm
LEADER_CAST_MS      = 250.0

PROP_K_SIDE  = 55.0         # ° de bias lateral máximo (evasión proporcional)
PROP_K_FRONT = 70.0         # ° de bias frontal máximo (tuneado en sim 2026-07-05)
AVOID_HORIZON = 0.45        # m — distancia de reacción (tuneado en sim 2026-07-05)

# SAMPLE (muestreo en dos urnas) y DECIDE (decisión colectiva), AttaBot.ino.
SAMPLE_DEFAULT_S = 600
SAMPLE_MIN_S     = 10
SAMPLE_MAX_S     = 3600
SEARCH_OBJECT_AHEAD_MM = 100.0   # dónde se informa el objeto, frente al robot
# Perillas de CP_CONFIG: viven en RAM y vuelven a esto al reiniciar.
CP_DEFAULTS = {'RANGE': 0.0, 'LOSS': 0, 'DISS_MEAN': 30.0, 'EXPL_SAMPLES': 2,
               'EXPL_MAX': 180.0, 'LISTEN': 0}
CP_BROADCAST_MS = 1000           # cada cuánto repite su OPINION quien difunde


class Decision:
    """DecisionState de src/decision/reglas.h: opinión propia (0 = urna A,
    1 = urna B), fase, muestras de la exploración en curso y vecinos oídos."""
    MAX_NEIGHBORS = 12

    def __init__(self):
        self.reset()

    def reset(self):
        self.active = False
        self.rule = 'dmvd'
        self.opinion = 0
        self.disseminating = False
        self.phase_end_ms = 0.0
        self.last_cast_ms = 0.0
        self.expl = [0, 0]
        self.quality = 0.0
        self.rounds = 0
        self.switches = 0
        self.heard = {}              # id → (opinión, calidad), en orden de llegada

    def hear(self, rid, op, q):
        """La última opinión oída de cada vecino; hasta MAX_NEIGHBORS vecinos."""
        if rid in self.heard or len(self.heard) < self.MAX_NEIGHBORS:
            self.heard[rid] = (op, q)


def to_float(text):
    """String::toFloat de Arduino: lo que no es número vale 0."""
    try:
        return float(text)
    except ValueError:
        return 0.0


def to_int(text):
    """String::toInt de Arduino: corta los decimales y lo que no es número vale 0."""
    try:
        return int(float(text))
    except ValueError:
        return 0


# Retardo tras completar una instrucción (instructionCompletedDelay, AttaBot.ino).
INSTRUCTION_DONE_MS = 400

# Estado de la sim → entero del enum RobotState del firmware (utils.h:160), para
# que GET_STATUS informe lo mismo que el robot real. SETTLE es la cola del giro
# y APPROACH es la aproximación de SEARCH_OBJECT.
FW_STATE = {'WAIT': 0, 'MOVE': 2, 'TURN': 3, 'SETTLE': 3, 'STOP': 4,
            'IDLE': 4, 'APPROACH': 12}

MOVE_SPEED   = 8.0          # rad/s de rueda (~178 mm/s)
TURN_SPEED   = 2.5          # rad/s de rueda (~77 °/s de giro)
# Giro asistido: los valores de AttaBot.ino desde 5f74bbf (13-10). Con el lead de
# 3° de antes cada giro quedaba ~2.5° corto, bajo la tolerancia, y no se corregía
# (igual en la sim: 65 giros con |err| medio 2.4°, 18-12).
TURN_LEAD    = 0.5          # ° de brake-lead (imuTurnBrakeLead)
TURN_TOL     = 3.0          # ° tolerancia final (imuTurnTolerance)
TURN_MAX_COR = 4            # correcciones iterativas máximas
SETTLE_MS    = 400          # imuTurnSettleMs

# MEET (congregación sobre un punto virtual). Mismos valores que el firmware:
# el anillo sale de la SEPARACIÓN entre slots vecinos, R = sep/(2·sin(π/n)), que
# es el radio con el que la CUERDA entre dos slots contiguos mide MEET_SEP.
MEET_SEP = 250.0            # mm centro a centro entre slots vecinos
MEET_RMIN = 200.0           # mm piso: cuerpo 150mm + error de pose
MEET_MAX_ROBOTS = 12        # = DisperseState::MAX_NEIGHBORS + 1 del firmware

BASE_ADDR = ('127.0.0.1', 6060)
PROFILES_PATH = os.path.join(os.path.dirname(__file__), '..', '..',
                             'robot_profiles.json')


def load_profile(robot_id):
    """Personalidad del robot real (ver robot_profiles.json). Sin perfil = ideal."""
    try:
        with open(PROFILES_PATH) as f:
            p = json.load(f).get(robot_id, {})
    except (FileNotFoundError, json.JSONDecodeError):
        p = {}
    return {
        'gyro_scale':    p.get('gyro_scale', 1.0),
        'yaw_scale_cal': p.get('yaw_scale_cal', 1.0),
        'enc_scale':     p.get('enc_scale', 1.0),
        'motor_bias':    p.get('motor_bias', 1.0),
    }


class AttabotFirmware:
    def __init__(self):
        self.robot = Robot()
        self.dt = int(self.robot.getBasicTimeStep()) * 2   # 16 ms
        self.robot_id = self.robot.getCustomData() or '1'
        self.name = self.robot.getName()
        self.profile = load_profile(self.robot_id)

        self.left = self.robot.getDevice('left wheel motor')
        self.right = self.robot.getDevice('right wheel motor')
        for m in (self.left, self.right):
            m.setPosition(float('inf'))
            m.setVelocity(0)
        self.enc_l = self.robot.getDevice('left wheel sensor')
        self.enc_r = self.robot.getDevice('right wheel sensor')
        self.gyro = self.robot.getDevice('gyro')
        self.irs = {k: self.robot.getDevice(f'ir {k}') for k in ('front', 'left', 'right')}
        for d in [self.enc_l, self.enc_r, self.gyro, *self.irs.values()]:
            d.enable(self.dt)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(('127.0.0.1', 6060 + int(self.robot_id)))
        except OSError:
            sys.exit(f'[{self.name}] puerto {6060 + int(self.robot_id)} ocupado — '
                     '¿hay OTRO Webots abierto con este mundo? Cerralo '
                     '(flatpak kill com.cyberbotics.webots) y hacé Reset (⏮).')
        self.sock.setblocking(False)

        # Estado de movimiento
        self.state = 'IDLE'          # IDLE | TURN | MOVE | SETTLE
        self.queue = []              # [('TURN', deg) | ('MOVE', mm)]
        self.yaw = 0.0               # ° marco cámara (integrado del gyro)
        self.prev_enc = (0.0, 0.0)
        self.turn_target = 0.0
        self.turn_acc = 0.0
        self.turn_corr = 0
        self.settle_until = 0
        self.move_target = 0.0
        self.move_acc = 0.0
        self.move_sign = 1

        # Navegación / EKF
        self.nav = EKFNav()
        self.ekf = EKF(0, 0, 0)
        self.ekf.initialized = False
        self.ekf_nav = False         # True → la nav usa la pose del EKF
        self.waiting_pos = False
        self.last_request = -1e9
        self.pose = None             # última pose ArUco recibida
        self.last_ekfpose = 0.0      # telemetría EKF_POSE periódica (2Hz)
        self.pose_reject_since = None  # desde cuándo la cámara manda imposibles
        self.last_pose_accept = None   # última pose que pasó el filtro (s)
        self.leader_sm = []          # ventana de SmoothLeaderPose
        self.last_leader_cast = -1e9

        # Sensores: máscara por canal (SENSOR_MASK) y umbral del central
        # (SENSOR_THRESHOLD). L/C/R del firmware ↔ left/front/right acá.
        self.mask = {'left': False, 'front': False, 'right': False}
        self.central_thr = 2         # default de centralIRThreshold

        # Calibración y control de bajo nivel. La sim usa cinemática ideal y no
        # tiene lazo PID de rueda ni encoders por pulsos, así que NADA de esto
        # cambia el movimiento: se guarda para que SETPPR/GETPPR/PID/KFPID
        # respondan lo mismo que el firmware y GET_STATUS eche el campo Cal:.
        self.ppr = 550.0
        self.yaw_scale = 1.0
        self.pid = (0.0, 0.0, 0.0)
        self.kf_pid = (0.0, 0.0, 0.0)

        self.count_messages = 0      # COUNT_MESSAGE / SEND_COUNT_MESSAGE
        self.wait_until = 0.0        # fin del estado WAIT
        self.robot_detected = None   # id del compañero que contestó CHECK_OBSTACLE

        # Evasión: 'binary' = umbral fijo (los IR de hoy); 'prop' = bias
        # proporcional a la distancia (lo que habilitaría un ToF VL53L0X)
        self.avoid_mode = 'binary'
        self.arena_w = ARENA_W_MM        # mm — vía NAV_CONFIG|ARENA (escape)
        self.arena_h = ARENA_H_MM
        self.ir_range = IR_THRESHOLD_M   # m — alcance efectivo del sensor
        self.prop_k_side = PROP_K_SIDE       # tuneables vía NAV_CONFIG|PROP|...
        self.prop_k_front = PROP_K_FRONT
        self.avoid_horizon = AVOID_HORIZON
        # Tracker de evasiones consecutivas → escape de deadlock (ver EVADE_*)
        self.evade_count = 0
        self.evade_last_ms = -1e9
        self.escaping = False        # True durante el rodeo comprometido (sin interrumpir)
        self.escape_toggle = False   # alterna el lado cuando ambos IR empatan

        # Random walk (RANDOMW): presupuesto de tiempo restante y contabilidad
        # al estilo del case RANDOM_WALK del firmware — se descuenta lo que duró
        # cada movimiento (incluidas evasiones) al volver a la cola vacía.
        self.rw_budget_ms = 0.0
        self.rw_last_ms = 0.0
        self.rw_obstacle = False   # espeja obstacleDetected: el próximo paso
                                   # será solo-giro, para despegarse

        # Búsqueda semántica (SEARCH_OBJECT|color): patrulla aleatoria +
        # aproximación al detectar + consulta de color (APDS virtual/real)
        self.search_color = None
        self.awaiting_color = False
        self.approach_start = 0
        # SAMPLE/DECIDE: el muestreo reusa la patrulla de la búsqueda con la
        # urna A como search_color; acá van las urnas y los contadores.
        self.sampling = None
        self.dec = Decision()
        self.cp = dict(CP_DEFAULTS)

        # Congregación (port del firmware nuevo: staging + slot del lado propio)
        self.cong_leader = None
        self.cong_idx = 0
        self.cong_n = 1
        self.parking_dist = 300.0
        self.slot = None
        self.slot_angle = None
        self.slot_radius = self.parking_dist   # crece si el líder quedó contra pared
        self.staging_done = False
        self.virtual_target = None   # CONGREGATION|VIRTUAL: punto fijo, sin líder
        self.self_seen = None        # pose propia SEGÚN el último NEIGHBOR_POSITIONS

        # Enjambre: dispersión (repulsión entre robots) y formaciones
        self.neighbors = {}          # id → (x, y) del último NEIGHBOR_POSITIONS
        self.disperse_target = None  # mm de separación objetivo (None = inactivo)
        self.disperse_settled = False
        self.disperse_blocked = 0    # rondas esperando a un id menor (anti-deadlock)
        self.disperse_dmin_hist = []  # últimas dmin p/ suavizar la confirmación
        self.formation = None        # None (congregación clásica) | linea | cuna | circulo
        self.formation_axis = 0.0    # ° extra sobre el eje perpendicular (base)

    # ── Utilidades ───────────────────────────────────────────────────────────
    def now_ms(self):
        return self.robot.getTime() * 1000

    def send_base(self, text):
        self.sock.sendto(text.encode(), BASE_ADDR)

    def debug(self, text):
        msg = f'DEBUG: -1, ID: {self.robot_id}, {text}'
        print(msg)
        self.send_base(msg)

    def read_ir(self):
        # Un canal enmascarado (SENSOR_MASK|X|1) se reporta SIEMPRE libre, como
        # en el firmware: es lo que se usa para silenciar un IR fantasma.
        return {k: (not self.mask[k]) and (d.getValue() < self.ir_range)
                for k, d in self.irs.items()}

    def read_ir_dist(self):
        """Distancias en metros (lo que daría un ToF real)."""
        return {k: d.getValue() for k, d in self.irs.items()}

    def escape_turn(self, d):
        """Lado del rodeo de escape: el que deja el tramo comprometido más
        adentro de la arena (lejos de paredes). Corrige el thrash en esquina
        que se veía cuando el IR-abierto apuntaba a una pared: proyecta el
        tramo de escape por cada lado y toma el más interior. Sin pose → cae
        al criterio IR (lado más lejano, alternando si empatan)."""
        if self.pose:
            px, py, _ = self.pose
            best, best_score = ESCAPE_TURN, -1e9
            for turn in (-ESCAPE_TURN, ESCAPE_TURN):
                th = math.radians((self.yaw + turn) % 360)
                ex = px + ESCAPE_MOVE * math.cos(th)
                ey = py + ESCAPE_MOVE * math.sin(th)
                score = min(ex, self.arena_w - ex, ey, self.arena_h - ey)
                if score > best_score:
                    best, best_score = turn, score
            return best
        if abs(d['left'] - d['right']) < 0.05:
            self.escape_toggle = not self.escape_toggle
            return -ESCAPE_TURN if self.escape_toggle else ESCAPE_TURN
        return -ESCAPE_TURN if d['left'] > d['right'] else ESCAPE_TURN

    def set_wheels(self, vl, vr):
        # Desbalance físico de motores del robot real (deriva en MOVE, giros
        # imperfectos). El closed-loop de TURN y las correcciones ArUco/EKF
        # lo compensan — igual que en el lab.
        b = self.profile['motor_bias']
        self.left.setVelocity(vl * b)
        self.right.setVelocity(vr / b)

    def stop_motors(self):
        self.set_wheels(0, 0)

    # ── Sensores → EKF (equivalente de EkfTick del firmware) ────────────────
    def sensor_tick(self):
        wz = self.gyro.getValues()[2]
        d_yaw = -math.degrees(wz) * (self.dt / 1000.0)   # CCW mundo → CW cámara
        d_yaw *= self.profile['gyro_scale']      # error físico del sensor
        d_yaw *= self.profile['yaw_scale_cal']   # corrección CALIBRATE (residuo real)
        self.yaw = (self.yaw + d_yaw) % 360

        enc_scale = self.profile['enc_scale']    # residuo de calibración PPR
        el, er = self.enc_l.getValue(), self.enc_r.getValue()
        d_l = (el - self.prev_enc[0]) * WHEEL_RADIUS_MM * enc_scale
        d_r = (er - self.prev_enc[1]) * WHEEL_RADIUS_MM * enc_scale
        self.prev_enc = (el, er)
        # Sin gate por estado, igual que EkfTick ahora: en un giro las ruedas van
        # en sentidos opuestos y el promedio da ~0 por construcción, mientras que
        # descartar por estado perdía todo lo que el robot anda fuera de MOVE
        # (la cola de cada instrucción, la aproximación de SEARCH_OBJECT).
        d = (d_l + d_r) / 2.0

        if self.state == 'TURN':
            self.turn_acc += d_yaw
        if self.state == 'MOVE':
            self.move_acc += abs(d)

        self.ekf.predict(d, d_yaw, self.dt / 1000.0)
        return d_yaw

    # ── Random walk (port 1:1 de SelectMovementRW, AttaBot.ino) ──────────────
    def select_rw(self):
        """UN paso del random walk: 15% giro+, 70% avance, 15% giro−. Tras un
        obstáculo el avance se anula (solo giros) — mismo sesgo del firmware."""
        p_move = 0 if self.rw_obstacle else 70
        self.rw_obstacle = False
        r = random.randrange(15 + p_move + 15)
        if r < 15:
            return ('TURN', float(random.choice(RW_ANGLES)))
        if r < 15 + p_move:
            return ('MOVE', float(random.choice(RW_ADVANCES)))
        return ('TURN', -float(random.choice(RW_ANGLES)))

    # ── Máquina de estados de movimiento ─────────────────────────────────────
    def start_next(self):
        if not self.queue and self.rw_budget_ms > 0 and not self.nav.is_active:
            # Contabilidad del firmware: al volver a la cola vacía se descuenta
            # lo que duró el movimiento anterior (evasiones incluidas) y, si
            # queda presupuesto, se encola el siguiente paso.
            now = self.now_ms()
            self.rw_budget_ms -= now - self.rw_last_ms
            self.rw_last_ms = now
            if self.rw_budget_ms > 0:
                self.queue.append(self.select_rw())
            else:
                self.rw_budget_ms = 0.0
                self.debug('Random Walk terminado')
        if not self.queue:
            self.state = 'IDLE'
            if self.nav.is_active and not self.waiting_pos:
                self.request_position()
            return
        kind, value = self.queue.pop(0)
        if kind == 'WAIT':
            self.stop_motors()
            self.wait_until = self.now_ms() + value
            self.state = 'WAIT'
        elif kind == 'MESSAGE_BASE':
            # StateMessageBase (estados.ino:301): manda READY si el argumento es
            # 1 y se queda en WAIT el retardo de instrucción completada.
            if int(value) == 1:
                self.send_base('READY')
            self.stop_motors()
            self.wait_until = self.now_ms() + INSTRUCTION_DONE_MS
            self.state = 'WAIT'
        elif kind in ('TURN', 'TURNC'):
            self.turn_target = value
            self.turn_acc = 0.0
            # correcciones sin brake-lead (fix validado en hardware 18/06:
            # el lead se comía las correcciones ≤3°)
            self.turn_lead = 0.0 if kind == 'TURNC' else TURN_LEAD
            self.state = 'TURN'
            s = TURN_SPEED if value >= 0 else -TURN_SPEED
            self.set_wheels(s, -s)
        else:  # MOVE
            self.move_target = abs(value)
            self.move_sign = 1 if value >= 0 else -1
            self.move_acc = 0.0
            self.state = 'MOVE'
            self.set_wheels(MOVE_SPEED * self.move_sign,
                            MOVE_SPEED * self.move_sign)

    def motion_tick(self):
        if self.state == 'WAIT':
            if self.now_ms() >= self.wait_until:
                self.start_next()
        elif self.state == 'TURN':
            remaining = abs(self.turn_target) - abs(self.turn_acc)
            if remaining <= self.turn_lead:
                self.stop_motors()
                self.settle_until = self.now_ms() + SETTLE_MS
                self.state = 'SETTLE'
        elif self.state == 'SETTLE':
            if self.now_ms() >= self.settle_until:
                err = self.turn_target - self.turn_acc
                if abs(err) > TURN_TOL and self.turn_corr < TURN_MAX_COR:
                    self.turn_corr += 1
                    self.debug(f'TURN corrección #{self.turn_corr}: {err:.1f}°')
                    self.queue.insert(0, ('TURNC', err))
                else:
                    self.debug(f'TURN IMU: objetivo={self.turn_target:.1f}° '
                               f'real={self.turn_acc:.1f}° err={err:.1f}° '
                               f'corr#{self.turn_corr}')
                    self.turn_corr = 0
                self.start_next()
        elif self.state == 'APPROACH':
            # Aproximación lenta al candidato hasta el alcance del APDS (~12cm)
            d = self.read_ir_dist()
            if d['front'] < 0.12:
                self.stop_motors()
                self.state = 'IDLE'
                self.awaiting_color = True
                self.approach_start = self.now_ms()
                self.send_base('COLOR_QUERY')
                self.debug('candidato al alcance — consultando color')
            elif d['front'] > 0.40:
                self.stop_motors()
                self.state = 'IDLE'
                self.debug('candidato perdido — sigo patrullando')
                self.request_position()
            elif self.now_ms() - self.approach_start > 6000:
                self.stop_motors()
                self.state = 'IDLE'
                if self.sampling:
                    self.sampling['timeout'] += 1
                    self.report_sample('agotada')
                self.evade_and_resume()
        elif self.state == 'MOVE':
            # Búsqueda activa: algo de frente = candidato → aproximarse en
            # vez de evadir (los laterales siguen evadiendo normal)
            # Difundiendo no se muestrea (Valentini, estados.ino): el objeto
            # se evade como cualquier obstáculo.
            if self.search_color and self.move_sign > 0 \
                    and not self.dec.disseminating \
                    and self.read_ir_dist()['front'] < 0.25:
                self.queue.clear()
                self.state = 'APPROACH'
                self.approach_start = self.now_ms()
                self.set_wheels(2.0, 2.0)
                self.debug('candidato detectado — aproximando')
                return
            # Sin chequeo de emergencia al RETROCEDER (los sensores frontales
            # siguen viendo el obstáculo del que nos alejamos)
            # Durante el rodeo comprometido (escaping) NO se interrumpe: el
            # tramo largo debe completarse para librar el obstáculo de lado.
            if self.move_sign > 0 and not self.escaping:
                if self.avoid_mode == 'prop':
                    # Proporcional: el bias ya curvó la ruta — frenar solo en
                    # emergencia real (el segmento en curso es recto)
                    d = self.read_ir_dist()
                    emergency = d['front'] < 0.15 or d['left'] < 0.10 \
                        or d['right'] < 0.10
                else:
                    emergency = any(self.read_ir().values())
                if emergency:
                    self.rw_obstacle = True   # el próximo paso RW será solo-giro
                    self.stop_motors()
                    # TURN positivo = derecha (CW visto desde arriba, marco
                    # cámara). Izquierda más libre → girar izquierda = negativo
                    d = self.read_ir_dist()
                    # Tracker de evasiones consecutivas (port de EvasionTracker,
                    # firmware utils.h:245): dentro de la ventana, cada evasión
                    # suma; tras N seguidas el rodeo suave está en deadlock
                    # (obstáculo entre robot y slot, u obstáculo+pared) → escape.
                    now = self.now_ms()
                    if now - self.evade_last_ms > EVADE_RESET_MS:
                        self.evade_count = 0
                    self.evade_count += 1
                    self.evade_last_ms = now
                    if self.evade_count >= EVADE_MAX:
                        # Giro grande + tramo largo SIN re-apuntar = rodeo que
                        # rompe el mínimo local. El lado se elige hacia el
                        # interior de la arena (escape_turn) para no meterse en
                        # la pared/esquina.
                        turn = self.escape_turn(d)
                        self.debug(f'DEADLOCK ({EVADE_MAX} evasiones) — escape '
                                   f'comprometido {turn:+.0f}°')
                        self.escaping = True
                        self.evade_count = 0
                        self.queue = [('MOVE', -150.0), ('TURN', turn),
                                      ('MOVE', ESCAPE_MOVE)]
                        self.start_next()
                        return
                    # Evasión normal COMPROMETIDA (giro ±60 + avance). Solo
                    # retroceder no basta: deja el obstáculo fuera de alcance y
                    # el re-planeo ciego vuelve a apuntarle.
                    side = -60.0 if d['left'] > d['right'] else 60.0
                    self.debug(f'MOVE interrumpido por IR — evasión {side:+.0f}°')
                    self.queue = [('MOVE', -80.0), ('TURN', side),
                                  ('MOVE', 120.0)]
                    self.start_next()
                    return
            if self.move_acc >= self.move_target:
                self.stop_motors()
                self.escaping = False   # fin del tramo (incl. rodeo de escape)
                self.debug('Movimiento completado')
                self.start_next()

    # ── MEET: reparto de slots del anillo por cercanía ───────────────────────
    def meet_slot_index(self, tx, ty, ring, n):
        """Port 1:1 de MeetSlotIndex() del firmware: greedy por cercanía + 2-opt.

        Que todos los robots lleguen al MISMO reparto sin negociar no es
        casualidad: el insumo es el último NEIGHBOR_POSITIONS, un mensaje
        idéntico para todos, y el orden por id fija el desempate. Por eso la
        pose propia sale de ese barrido (`self.self_seen`) y no de `self.pose`,
        que cada robot refresca en un instante distinto.
        """
        pts = dict(self.neighbors)
        pts[self.robot_id] = self.self_seen or (
            (self.pose[0], self.pose[1]) if self.pose else (0.0, 0.0))
        ids = sorted(pts, key=int)[:n]
        count = len(ids)
        if count <= 1:
            return 0
        pos = [pts[i] for i in ids]
        slots = [(tx + ring * math.cos(2.0 * math.pi * s / count),
                  ty + ring * math.sin(2.0 * math.pi * s / count))
                 for s in range(count)]

        asg = list(range(count))
        free_r, free_s = set(range(count)), set(range(count))
        while free_r and free_s:                    # greedy: el par más corto gana
            r, s = min(((r, s) for r in free_r for s in free_s),
                       key=lambda p: math.dist(pos[p[0]], slots[p[1]]))
            asg[r] = s
            free_r.discard(r)
            free_s.discard(s)

        # 2-opt: intercambiar dos slots mientras eso acorte la suma de recorridos.
        # Es lo que garantiza que no queden caminos CRUZADOS — si dos se cruzaran,
        # intercambiarlos acortaría la suma por desigualdad triangular. El greedy
        # solo no lo asegura. El epsilon evita el intercambio eterno de empatados.
        for _ in range(2 * MEET_MAX_ROBOTS):
            improved = False
            for a in range(count - 1):
                for b in range(a + 1, count):
                    now = (math.dist(pos[a], slots[asg[a]])
                           + math.dist(pos[b], slots[asg[b]]))
                    swp = (math.dist(pos[a], slots[asg[b]])
                           + math.dist(pos[b], slots[asg[a]]))
                    if swp < now - 0.01:
                        asg[a], asg[b] = asg[b], asg[a]
                        improved = True
            if not improved:
                break
        return asg[ids.index(self.robot_id)] if self.robot_id in ids else 0

    # ── Navegación (ciclo GT del firmware) ───────────────────────────────────
    def request_position(self):
        self.waiting_pos = True
        self.escaping = False    # el rodeo terminó; nav re-planifica limpio
        self.last_request = self.now_ms()
        self.send_base('REQUEST_POSITION')

    def prop_step(self, pose):
        """Paso de navegación con evasión PROPORCIONAL a la distancia (ToF).
        Mismo contrato que EKFNav.step_pose; el bias crece al acercarse en
        vez de saltar a un ángulo fijo, y el segmento se acorta cerca de
        obstáculos. Experimental — si valida, se porta al firmware real."""
        px, py, pangle = pose
        if self.nav.has_reached(px, py):
            self.nav.is_active = False
            return None
        dx = self.nav.goal_x - px
        dy = self.nav.goal_y - py
        dist = math.hypot(dx, dy)
        goal_angle = math.degrees(math.atan2(dy, dx)) % 360

        # Horizonte de reacción ≠ alcance del sensor: con ToF de 0.6m el robot
        # vería las paredes de la arena casi siempre — solo reaccionamos a lo
        # que está a menos de AVOID_HORIZON (el sensor más corto lo limita)
        h = min(self.ir_range, self.avoid_horizon)
        d = self.read_ir_dist()
        prox = {k: max(0.0, 1.0 - v / h) for k, v in d.items()}
        # Repulsión lateral: alejarse del lado más cercano, gradualmente.
        # Bias positivo = girar derecha ⇒ derecha ocupada resta, izquierda suma
        bias = self.prop_k_side * (prox['left'] - prox['right'])
        # Frontal: abrirse ALEJÁNDOSE del lado del goal — rodear por el lado
        # del goal hace que corte la esquina rozando el obstáculo (medido)
        if prox['front'] > 0:
            rel_goal = normalize_angle(goal_angle - pangle)
            sign = -1 if rel_goal >= 0 else 1
            bias += sign * self.prop_k_front * prox['front']

        worst = max(prox.values())
        seg = min(dist * 0.9, SEGMENT_DISTANCE) * (1.0 - 0.7 * worst)
        seg = max(40.0, seg)

        final_angle = (goal_angle + bias) % 360
        angle_diff = normalize_angle(final_angle - pangle)
        self.nav.steps += 1
        return math.radians(angle_diff) * CENTER_TO_WHEEL, seg

    def nav_step(self, pose):
        if self.avoid_mode == 'prop':
            result = self.prop_step(pose)
        else:
            # (Fix 2026-07-05: el espejo izq/der del port 2D se corrigió en
            # attabot_sim/ekf_sim — ya no hace falta adaptador.)
            result = self.nav.step_pose(pose, self.read_ir())
        if result is None:
            # ¿Etapa de staging de congregación completada?
            if self.cong_leader and not self.staging_done and self.slot:
                self.staging_done = True
                self.nav.start(*self.slot)
                self.debug(f'staging listo, entrando al slot {self.slot}')
                self.nav_step(pose)
                return
            if self.search_color:
                # Punto de patrulla alcanzado sin hallazgo → siguiente
                gx = random.uniform(350, self.arena_w - 350)
                gy = random.uniform(350, self.arena_h - 350)
                self.nav.start(gx, gy)
                self.debug(f'patrulla → ({gx:.0f},{gy:.0f})')
                self.nav_step(pose)
                return
            self.debug(f'NAV: llegó a ({pose[0]:.1f},{pose[1]:.1f})')
            return
        arc_mm, seg = result
        deg = math.degrees(arc_mm / CENTER_TO_WHEEL)
        self.queue = []
        if abs(deg) > 5:
            self.queue.append(('TURN', deg))
        self.queue.append(('MOVE', seg))
        self.start_next()

    # ── Congregación y formaciones ───────────────────────────────────────────
    def formation_slot(self, lx, ly, lang):
        """Posición del slot propio según la figura activa.

        linea: fila perpendicular al heading del líder, alternando lados
               (idx 0→+1, 1→−1, 2→+2, ...), separación = parking_dist.
        cuna:  V detrás del líder (offset diagonal atrás-lateral).
        circulo / congregación clásica: distribución angular (con el latch
               del lado del follower cuando n=1 — fix de julio).
        """
        s = self.parking_dist
        if self.formation in ('linea', 'cuna'):
            rad = math.radians(lang)
            hx, hy = math.cos(rad), math.sin(rad)      # heading del líder
            # Eje de la fila: perpendicular al heading + offset que asigna la
            # base cuando la línea no cabe en la arena (FORMATION|...|axis)
            pa = rad + math.pi / 2 + math.radians(self.formation_axis)
            px, py = math.cos(pa), math.sin(pa)
            k = self.cong_idx // 2 + 1
            side = 1 if self.cong_idx % 2 == 0 else -1
            if self.formation == 'linea':
                ox, oy = side * k * s * px, side * k * s * py
            else:
                ox = -k * s * hx + side * k * s * px
                oy = -k * s * hy + side * k * s * py
            return (lx + ox, ly + oy)
        # circulo explícito o congregación clásica
        if self.slot_angle is None:
            single = (self.cong_n == 1 and self.formation is None and self.pose)
            bearing = (math.atan2(self.pose[1] - ly, self.pose[0] - lx)
                       if single else 0.0)
            self.slot_angle, self.slot_radius = self.safe_ring_slot(
                lx, ly, self.cong_idx, max(1, self.cong_n), s, bearing, single)
        a = self.slot_angle
        r = self.slot_radius
        return (lx + r * math.cos(a), ly + r * math.sin(a))

    def safe_ring_slot(self, lx, ly, idx, n, nominal_r, bearing, use_bearing):
        """Port 1:1 de SafeRingSlotAngle del firmware. Anillo wall-safe
        DETERMINISTA: todos los seguidores calculan el mismo con datos que ya
        comparten (líder, n, arena) y cada uno toma su índice. La corrección
        greedy por-robot ENCIMABA slots contra la pared (medido 2026-07-27:
        5 de 9 slots a 31-62mm entre sí, enjambre sin asentar). Los n slots se
        reparten sobre el arco seguro más largo; si no alcanza para n cuerpos
        (MIN_ARC c/u), el radio crece. Retorna (ángulo, radio_efectivo)."""
        MARGIN, MIN_ARC, NS = 200.0, 250.0, 72
        STEP = 2.0 * math.pi / NS
        fallback = bearing if use_bearing else 2.0 * math.pi * idx / n
        for gi, g in enumerate((1.0, 1.2, 1.4, 1.7, 2.0, 2.5)):
            r = nominal_r * g
            safe = [(MARGIN <= lx + r * math.cos(k * STEP) <= self.arena_w - MARGIN
                     and MARGIN <= ly + r * math.sin(k * STEP) <= self.arena_h - MARGIN)
                    for k in range(NS)]
            if all(safe):
                return fallback, r
            if not any(safe):
                continue
            best_start = best_len = cur_len = 0
            cur_start = -1
            for k in range(2 * NS):
                if safe[k % NS]:
                    if cur_len == 0:
                        cur_start = k % NS
                    cur_len += 1
                    if best_len < cur_len <= NS:
                        best_len, best_start = cur_len, cur_start
                else:
                    cur_len = 0
            arc = best_len * STEP
            if r * arc >= n * MIN_ARC or gi == 5:
                a0 = best_start * STEP
                if use_bearing:
                    rel = (bearing - a0) % (2.0 * math.pi)
                    if rel <= arc:
                        return bearing, r
                    return (a0 if (2.0 * math.pi - rel) < (rel - arc)
                            else a0 + arc), r
                return a0 + (idx + 0.5) * arc / n, r
        return fallback, nominal_r

    def on_leader_position(self, lx, ly, lang):
        self.slot = self.formation_slot(lx, ly, lang)
        if self.staging_done:
            goal = self.slot
        elif self.formation in ('linea', 'cuna'):
            # Staging POR DETRÁS de la fila (opuesto al heading del líder):
            # cada robot entra a su slot por su propio carril. Staging radial
            # aquí haría que el corredor de aproximación pase sobre los slots
            # de los vecinos (churn de evasiones IR, visto en el E2E).
            rad = math.radians(lang)
            goal = (self.slot[0] - 150 * math.cos(rad),
                    self.slot[1] - 150 * math.sin(rad))
        else:
            # Congregación/círculo: staging radial 150mm más lejos del líder
            dx, dy = self.slot[0] - lx, self.slot[1] - ly
            d = math.hypot(dx, dy) or 1.0
            goal = (self.slot[0] + 150 * dx / d, self.slot[1] + 150 * dy / d)
        if not self.nav.is_active:
            self.nav.start(*goal)
            self.debug(f'{self.formation or "CONGREGATION"} slot '
                       f'{self.cong_idx}/{self.cong_n} → '
                       f'{"parking" if self.staging_done else "staging"} '
                       f'({goal[0]:.0f},{goal[1]:.0f})')
            self.request_position()
        else:
            self.nav.goal_x, self.nav.goal_y = goal

    # ── Dispersión (repulsión entre vecinos) ─────────────────────────────────
    def maybe_disperse_hop(self):
        """Con NEIGHBOR_POSITIONS fresco: si el vecino más cercano está a menos
        del objetivo, saltar ~350mm en la dirección de repulsión (suma 1/d²)."""
        if (not self.disperse_target or self.nav.is_active
                or self.state != 'IDLE' or not self.pose or not self.neighbors):
            return
        x, y, _ = self.ekf.pose() if self.ekf_nav and self.ekf.initialized else self.pose
        dists = {rid: math.hypot(x - nx, y - ny)
                 for rid, (nx, ny) in self.neighbors.items()}
        dmin = min(dists.values())
        # Suavizado: decidir la confirmación sobre la MEDIANA de las últimas 3
        # lecturas de dmin. Un solo tick de NEIGHBOR con jitter no debe disparar
        # ni cancelar la confirmación — filtra outliers de medición (robot 4
        # llegó a auto-medir 555mm en un hop intermedio estando ya a 892mm real).
        self.disperse_dmin_hist = (self.disperse_dmin_hist + [dmin])[-3:]
        dmin_s = sorted(self.disperse_dmin_hist)[len(self.disperse_dmin_hist) // 2]
        # Histéresis de 80mm (~2σ del jitter ArUco): un robot satisfecho no se
        # des-satisface por ruido de medición
        settle_at = self.disperse_target - (80 if self.disperse_settled else 0)
        if dmin_s >= settle_at:
            if not self.disperse_settled:
                self.disperse_settled = True
                self.debug(f'dispersión lograda — vecino más cercano a {dmin_s:.0f}mm')
            return
        self.disperse_settled = False
        # Turno secuencial: solo salta el de MENOR id entre los que están
        # demasiado cerca — el resto espera quieto. Con todos moviéndose a la
        # vez, cada hop interrumpe al vecino por IR (947 evasiones en el E2E).
        # Margen de 100mm: un vecino en la banda de jitter no bloquea (él se
        # cree satisfecho y no se moverá — deadlock visto en el E2E #2). Y si
        # igual quedamos bloqueados ~10s, saltar de todos modos.
        blocking = [rid for rid, d in dists.items()
                    if d < self.disperse_target - 100]
        if any(int(rid) < int(self.robot_id) for rid in blocking):
            self.disperse_blocked += 1
            if self.disperse_blocked < 10:
                return
        self.disperse_blocked = 0
        vx = vy = 0.0
        for nx, ny in self.neighbors.values():
            d = max(math.hypot(x - nx, y - ny), 1.0)
            vx += (x - nx) / d ** 2
            vy += (y - ny) / d ** 2
        norm = math.hypot(vx, vy)
        if norm < 1e-9:
            ang = random.uniform(0, 2 * math.pi)
            vx, vy, norm = math.cos(ang), math.sin(ang), 1.0
        # Candidatos: repulsión directa y sus dos rotaciones ±90° (escape de
        # esquina). Se elige el que deje al vecino más cercano lejos SIN pegarse
        # a una pared: un objetivo en la esquina maximiza la separación pero deja
        # al robot raspando dos muros → decenas de evasiones IR y un IDLE que
        # nunca llega (robot 4 acumuló 348 evasiones así, target hacia (350,1200)).
        # El bono de holgura (≤+150mm) desempata hacia el interior cuando la
        # separación de los candidatos es comparable.
        best, best_score = None, -1e9
        for rvx, rvy in ((vx, vy), (-vy, vx), (vy, -vx)):
            gx = min(2050.0, max(350.0, x + rvx / norm * 450.0))
            gy = min(1200.0, max(350.0, y + rvy / norm * 450.0))
            if math.hypot(gx - x, gy - y) < 100.0:
                continue
            nd = min(math.hypot(gx - nx, gy - ny)
                     for nx, ny in self.neighbors.values())
            wall_clear = min(gx - 350.0, 2050.0 - gx, gy - 350.0, 1200.0 - gy)
            score = nd + 0.5 * min(wall_clear, 300.0)
            if score > best_score:
                best, best_score = (gx, gy), score
        if best is None:
            return
        gx, gy = best
        self.nav.start(gx, gy)
        self.debug(f'dispersión: hop → ({gx:.0f},{gy:.0f}) '
                   f'(vecino a {dmin:.0f}mm)')
        self.nav_step((x, y, self.pose[2]))

    # ── Protocolo UDP ────────────────────────────────────────────────────────
    def smooth_leader_pose(self, x, y, ang):
        """Port de SmoothLeaderPose (navegacion.ino:95): media móvil de las
        últimas N poses, con el ángulo promediado por sin/cos para que no salte
        en el cruce por 0°. Sin esto el ruido de la cámara del líder se propaga
        al goal de todos los seguidores.

        Si la pose nueva se aleja de la media más que LEADER_SMOOTH_RESET, la
        ventana se descarta: el líder se movió de verdad y promediar con el
        pasado lo dejaría atrás."""
        if self.leader_sm:
            ax = sum(p[0] for p in self.leader_sm) / len(self.leader_sm)
            ay = sum(p[1] for p in self.leader_sm) / len(self.leader_sm)
            if math.hypot(x - ax, y - ay) > LEADER_SMOOTH_RESET:
                self.leader_sm.clear()
        rad = math.radians(ang)
        self.leader_sm.append((x, y, math.sin(rad), math.cos(rad)))
        del self.leader_sm[:-LEADER_SMOOTH_N]      # buffer circular de N
        n = len(self.leader_sm)
        return (sum(p[0] for p in self.leader_sm) / n,
                sum(p[1] for p in self.leader_sm) / n,
                math.degrees(math.atan2(sum(p[2] for p in self.leader_sm),
                                        sum(p[3] for p in self.leader_sm))) % 360)

    def cast_leader_position(self, x, y, ang):
        """Difunde la pose del líder ya suavizada. El firmware manda el
        datagrama dos veces porque el broadcast WiFi no tiene ACK; en localhost
        no se pierde, así que va una sola. base_camera lo retransmite."""
        lx, ly, lang = self.smooth_leader_pose(x, y, ang)
        self.send_base(
            f'LEADER_POSITION|{self.robot_id}|{lx:.1f}|{ly:.1f}|{lang:.1f}')

    def pose_jump_ok(self, x, y, ang):
        """AcceptCameraPose del firmware. False = descartar esta pose.

        ¿Pudo el robot llegar ahí desde donde la cámara lo vio por última vez?
        El tope crece con el tiempo transcurrido desde la última pose aceptada.
        """
        now = self.now_ms() / 1000.0     # reloj de simulación = millis() del robot
        if self.last_pose_accept is None:
            self.last_pose_accept = now
            return True

        dt = now - self.last_pose_accept
        max_dist = PLAUSIBLE_SPEED_MMS * dt + POSE_JITTER_MM
        max_turn = PLAUSIBLE_TURN_DPS * dt + POSE_JITTER_DEG
        px, py, pang = self.pose
        jump = math.hypot(x - px, y - py)
        dang = abs(normalize_angle(ang - pang))

        if jump > max_dist or dang > max_turn:
            if self.pose_reject_since is None:
                self.pose_reject_since = now
            if now - self.pose_reject_since < POSE_RESYNC_S:
                self.debug(f'WARNING: pose imposible {jump:.0f}mm/{dang:.0f}° en '
                           f'{dt:.2f}s (tope {max_dist:.0f}mm/{max_turn:.0f}°) '
                           f'— ignorada')
                return False
            self.debug(f'WARNING: pose imposible sostenida '
                       f'{now - self.pose_reject_since:.1f}s — re-sincronizando')

        self.pose_reject_since = None
        self.last_pose_accept = now
        return True

    def full_reset(self):
        """Reset de CONFIG|START (comandos.ino:80): deja el robot como recién
        arrancado. Importa que limpie el rol de congregación — un robot que
        quedó de LÍDER en la corrida anterior seguiría difundiendo
        LEADER_POSITION a 4 Hz en la siguiente e inundaría la red."""
        self.cong_leader = None
        self.virtual_target = None
        self.formation = None
        self.disperse_target = None
        self.search_color = None
        self.awaiting_color = False
        self.sampling = None             # sin SAMPLE_END, como el firmware
        self.dec.reset()
        self.nav.is_active = False
        self.rw_budget_ms = 0.0
        self.queue.clear()
        self.ekf.initialized = False
        self.pose = None
        self.pose_reject_since = None
        self.last_pose_accept = None
        self.leader_sm.clear()
        self.evade_count = 0
        self.escaping = False
        self.robot_detected = None
        self.count_messages = 0
        self.stop_motors()
        self.state = 'IDLE'

    def clear_evasion(self, hard):
        """CLEAR_EVASION (hard=True) y RESET_EVASION (hard=False).

        Los dos limpian el estado de evasión; solo CLEAR_EVASION además tira la
        cola de instrucciones y frena, como en el firmware."""
        self.evade_count = 0
        self.evade_last_ms = -1e9
        self.escaping = False
        self.robot_detected = None
        if hard:
            self.queue.clear()
            self.stop_motors()
            self.state = 'IDLE'

    # ── Muestreo en dos urnas y decisión colectiva (SAMPLE, DECIDE) ──────────
    # Port de StartSampling/FinishSampling/ReportSample (comandos.ino,
    # motores.ino) y del ciclo de decisión de navegacion.ino. La clasificación
    # es la de la sim: el color llega como etiqueta de base_camera, sin RGBC.
    def robot_pose(self):
        """robotPose del firmware: la última pose de cámara, o la del EKF."""
        if self.pose is not None:
            return self.pose
        return self.ekf.pose() if self.ekf.initialized else (0.0, 0.0, 0.0)

    def start_sampling(self, a, b, seconds, who):
        colores = ('rojo', 'verde', 'azul')
        if a not in colores or b not in colores or a == b:
            self.send_base(f'{who}: RECHAZADO, van dos colores distintos de '
                           'rojo/verde/azul')
            return False
        if not SAMPLE_MIN_S <= seconds <= SAMPLE_MAX_S:
            self.send_base(f'{who}: RECHAZADO, duracion fuera de '
                           f'{SAMPLE_MIN_S}..{SAMPLE_MAX_S} s')
            return False
        self.dec.reset()
        self.sampling = {'A': a, 'B': b, 'end_ms': self.now_ms() + seconds * 1000.0,
                         'nA': 0, 'nB': 0, 'none': 0, 'timeout': 0}
        self.search_color = a
        self.awaiting_color = False
        self.queue.clear()
        gx = random.uniform(350, self.arena_w - 350)
        gy = random.uniform(350, self.arena_h - 350)
        self.nav.start(gx, gy)
        self.debug(f'{who}: {a} contra {b} durante {seconds} s')
        self.request_position()
        return True

    def report_sample(self, clase):
        """SAMPLE|id|x|y|clase|R|G|B|C|nA|nB|ninguno|agotadas. RGBC va en 0: la
        sim no modela el APDS9960 (igual que el firmware en una agotada)."""
        x, y, ang = self.robot_pose()
        ox = x + SEARCH_OBJECT_AHEAD_MM * math.cos(math.radians(ang))
        oy = y + SEARCH_OBJECT_AHEAD_MM * math.sin(math.radians(ang))
        s = self.sampling
        self.send_base(f'SAMPLE|{self.robot_id}|{ox:.0f}|{oy:.0f}|{clase}|0|0|0|0'
                       f'|{s["nA"]}|{s["nB"]}|{s["none"]}|{s["timeout"]}')

    def evade_and_resume(self):
        """SearchEvadeAndResume: se aleja del candidato y sigue patrullando, o
        cierra el muestreo si ya no le queda tiempo."""
        if self.sampling and self.now_ms() >= self.sampling['end_ms']:
            self.finish_sampling('tiempo')
            return
        # Punto de patrulla nuevo: con el de antes el robot volvía al mismo
        # objeto (18-12: un robot leyó 33 veces el mismo). El firmware sigue en
        # RANDOM_WALK con otra dirección después de evadir.
        if self.search_color:
            self.nav.start(random.uniform(350, self.arena_w - 350),
                           random.uniform(350, self.arena_h - 350))
        self.queue = [('MOVE', -80.0), ('TURN', 60.0), ('MOVE', 120.0)]
        self.start_next()

    def finish_sampling(self, reason):
        s = self.sampling
        self.send_base(f'SAMPLE_END|{self.robot_id}|{s["A"]}|{s["nA"]}|{s["B"]}'
                       f'|{s["nB"]}|{s["none"]}|{s["timeout"]}|{reason}')
        self.debug(f'SAMPLE: terminado ({reason})')
        self.decision_finish()
        self.sampling = None
        self.search_color = None
        self.awaiting_color = False
        self.nav.is_active = False
        self.queue.clear()
        self.stop_motors()
        self.state = 'IDLE'

    def decision_color(self, op):
        return self.sampling['A'] if op == 0 else self.sampling['B']

    def decision_report(self, phase):
        d = self.dec
        self.send_base(f'DECISION|{self.robot_id}|{phase}|'
                       f'{self.decision_color(d.opinion)}|{d.quality:.2f}|'
                       f'{len(d.heard)}|{d.rounds}|{d.switches}')

    def decision_start_exploration(self):
        d = self.dec
        d.disseminating = False
        d.expl = [0, 0]
        d.heard.clear()
        d.phase_end_ms = self.now_ms() + self.cp['EXPL_MAX'] * 1000.0
        self.decision_report('explora')

    def decision_start_dissemination(self):
        """Difunde un tiempo exponencial de media DISS_MEAN·q; sin muestras no
        hay calidad que anunciar y vuelve a explorar."""
        d = self.dec
        total = d.expl[0] + d.expl[1]
        if total == 0:
            self.decision_report('sin_muestras')
            self.decision_start_exploration()
            return
        d.quality = d.expl[d.opinion] / total
        u = random.randint(1, 1000000) / 1000000.0       # (0, 1], como el firmware
        dur_s = -self.cp['DISS_MEAN'] * d.quality * math.log(u)
        d.disseminating = True
        if not self.cp['LISTEN']:
            d.heard.clear()
        d.phase_end_ms = self.now_ms() + dur_s * 1000.0
        d.last_cast_ms = 0.0
        self.decision_report('difunde')

    def decision_apply_rule(self):
        d = self.dec
        before = d.opinion
        vecinos = list(d.heard.values())
        if vecinos:
            if d.rule == 'dmvd':
                d.opinion = random.choice(vecinos)[0]
            elif d.rule == 'dc':
                op, q = random.choice(vecinos)
                if q > d.quality:
                    d.opinion = op
            else:                                   # dmmd: mayoría con la propia
                votos = [1 - d.opinion, d.opinion]
                for op, _ in vecinos:
                    votos[op] += 1
                if votos[0] > votos[1]:
                    d.opinion = 0
                elif votos[1] > votos[0]:
                    d.opinion = 1
        d.rounds += 1
        if d.opinion != before:
            d.switches += 1
        self.decision_report('decide')

    def decision_on_sample(self, urn):
        """Las muestras que llegan difundiendo no cuentan: la calidad es de la
        exploración."""
        d = self.dec
        if not d.active or d.disseminating:
            return
        d.expl[urn] += 1
        if d.expl[0] + d.expl[1] >= self.cp['EXPL_SAMPLES']:
            self.decision_start_dissemination()

    def decision_tick(self):
        d = self.dec
        if not d.active:
            return
        now = self.now_ms()
        if d.disseminating:
            if d.last_cast_ms == 0 or now - d.last_cast_ms >= CP_BROADCAST_MS:
                d.last_cast_ms = now
                x, y, _ = self.robot_pose()
                # Sin broadcast en localhost: va a la base, que lo reenvía.
                self.send_base(f'OPINION|{self.robot_id}|{x:.0f}|{y:.0f}|'
                               f'{self.decision_color(d.opinion)}|{d.quality:.2f}')
            if now >= d.phase_end_ms:
                self.decision_apply_rule()
                self.decision_start_exploration()
        elif now >= d.phase_end_ms:
            self.decision_start_dissemination()

    def decision_finish(self):
        if not self.dec.active:
            return
        self.decision_report('fin')
        self.dec.reset()

    def cp_config_line(self, ok):
        c = self.cp
        return (f'CP_CONFIG{"" if ok else " RECHAZADO"}: RANGE={c["RANGE"]:.0f} '
                f'LOSS={c["LOSS"]} DISS_MEAN={c["DISS_MEAN"]:.1f} '
                f'EXPL_SAMPLES={c["EXPL_SAMPLES"]} EXPL_MAX={c["EXPL_MAX"]:.0f} '
                f'LISTEN={c["LISTEN"]}')

    def status_line(self):
        """Réplica del STATUS de HandleGetStatus (comandos.ino:880), campo por
        campo, para que ir_check.py y el agente parseen lo mismo del robot real
        y del simulado.

        `Prox:` va en -1 a propósito: el firmware informa la proximidad cruda
        del APDS9960 (0..255) y la sim no modela ese sensor — mide distancia.
        Inventar una curva sería fingir un dato que no existe."""
        ir = self.read_ir()
        px, py, pang = self.pose if self.pose else (0.0, 0.0, 0.0)
        e = self.ekf
        return (f'STATUS|ID:{self.robot_id}'
                f'|State:{FW_STATE.get(self.state, 4)}'
                f'|NAV:{int(self.nav.is_active)}'
                f'|Evading:{int(self.escaping)}'
                f'|Obs:{int(any(ir.values()))}'
                f'|Sensors:L{int(ir["left"])}-C{int(ir["front"])}-R{int(ir["right"])}'
                f'|Prox:-1|Thr:{self.central_thr}'
                f'|Mask:L{int(self.mask["left"])}-C{int(self.mask["front"])}'
                f'-R{int(self.mask["right"])}'
                f'|Pos:({px:.1f},{py:.1f},{pang:.1f})'
                f'|Goal:({self.nav.goal_x:.1f},{self.nav.goal_y:.1f})'
                f'|Yaw:{self.yaw:.1f}|IMU:1'
                f'|EKF:({e.x:.0f},{e.y:.0f},{e.pose()[2]:.0f})'
                f'|Cal:(ppr={self.ppr:.2f},yaw_s={self.yaw_scale:.4f})'
                f'|EkfNav:{int(self.ekf_nav)}')

    def handle(self, msg):
        parts = msg.split('|')
        cmd = parts[0]

        if cmd == 'POSE':
            # Port de HandlePose (comandos.ino:194). La Base EMPUJA esto ~20 Hz
            # sin que nadie lo pida; POSITION_RESPONSE, en cambio, solo llega
            # cuando el robot PREGUNTA — cada 15-23 s por robot, medido en el
            # lab. Sin este camino el EKF pasaba todo ese rato integrando
            # gyro+encoders a ciegas mientras se tiraban ~400 correcciones.
            #
            # NO dispara nav_step, igual que el firmware: la navegación sigue
            # siendo pull (POSITION_RESPONSE → ReactiveNavStep). Correrla a
            # 20 Hz cambiaría el comportamiento por completo.
            x, y, ang = float(parts[1]), float(parts[2]), float(parts[3])
            if self.pose is not None and not self.pose_jump_ok(x, y, ang):
                return                      # pose rechazada: tampoco entra al EKF
            self.pose = (x, y, ang)
            if not self.ekf.initialized:
                # Como el firmware: inicializar acá es mejor que esperar al
                # primer REQUEST_POSITION.
                self.ekf = EKF(x, y, ang)
                self.ekf.initialized = True
            else:
                self.ekf.update_aruco(x, y, ang)
            # El líder difunde su pose a 4 Hz (POSE llega a 20).
            if self.cong_leader == self.robot_id and \
                    self.now_ms() - self.last_leader_cast >= LEADER_CAST_MS:
                self.last_leader_cast = self.now_ms()
                self.cast_leader_position(x, y, ang)

        elif cmd == 'POSITION_RESPONSE':
            self.waiting_pos = False
            x, y, ang = float(parts[1]), float(parts[2]), float(parts[3])
            self.pose = (x, y, ang)
            was_init = self.ekf.initialized
            if not was_init:
                self.ekf = EKF(x, y, ang)
                self.ekf.initialized = True
            else:
                innov = math.hypot(x - self.ekf.x, y - self.ekf.y)
                self.ekf.update_aruco(x, y, ang)
                self.debug(f'EKF innov={innov:.0f}mm '
                           f'est=({self.ekf.x:.0f},{self.ekf.y:.0f})')
            if self.virtual_target is not None:
                # Sin líder que difunda: el punto fijo dispara el recálculo acá
                self.on_leader_position(self.virtual_target[0],
                                        self.virtual_target[1], 0.0)
            if self.cong_leader == self.robot_id:
                # Sin throttle, como el firmware: este camino ya es esporádico.
                self.cast_leader_position(x, y, ang)
            if self.nav.is_active and self.state == 'IDLE':
                self.nav_step(self.ekf.pose() if self.ekf_nav else self.pose)

        elif cmd in ('POSITIONGT', 'GT'):
            self.rw_budget_ms = 0.0   # como el instructionList.clear() del firmware
            self.nav.start(float(parts[1]), float(parts[2]))
            self.debug(f'GT iniciado: goal=({parts[1]},{parts[2]})')
            self.request_position()

        elif cmd == 'MOVE':
            self.queue.append(('MOVE', float(parts[1])))
            if self.state == 'IDLE':
                self.start_next()

        elif cmd == 'TURN':
            self.queue.append(('TURN', float(parts[1])))
            if self.state == 'IDLE':
                self.start_next()

        elif cmd == 'RANDOMW':
            # RANDOMW|segundos — protocolo del paper: 60s antes de congregar
            self.rw_budget_ms = float(parts[1]) * 1000.0
            self.rw_last_ms = self.now_ms()
            self.rw_obstacle = False
            self.debug(f'Random walk: {parts[1]}s')
            if self.state == 'IDLE' and not self.queue:
                self.queue.append(self.select_rw())
                self.start_next()

        elif cmd == 'MEET':
            # MEET|x|y[|R] — port del handler homónimo del firmware. Es lo que
            # manda campana.py en la fase de congregación del paper; sin este
            # bloque la réplica lo ignoraba en silencio y la fase entera era un
            # no-op (los robots quedaban donde los dejó el random walk).
            #
            # A diferencia de CONGREGATION|VIRTUAL, acá la base NO reparte los
            # slots: cada robot calcula el suyo desde el último
            # NEIGHBOR_POSITIONS, que es idéntico para todos.
            self.rw_budget_ms = 0.0
            tx, ty = float(parts[1]), float(parts[2])
            n = min(len(self.neighbors) + 1, MEET_MAX_ROBOTS)
            ring = (MEET_SEP / (2.0 * math.sin(math.pi / n)) if n >= 2
                    else MEET_RMIN)
            ring = max(ring, MEET_RMIN)
            if len(parts) > 3 and parts[3]:
                forced = float(parts[3])
                if 150.0 <= forced <= 600.0:
                    ring = forced
            self.cong_leader = 'VIRTUAL'
            self.virtual_target = (tx, ty)
            self.cong_n = n
            self.cong_idx = self.meet_slot_index(tx, ty, ring, n)
            self.slot = None
            self.slot_angle = None
            self.slot_radius = ring
            self.parking_dist = ring
            self.staging_done = False
            self.nav.is_active = False
            self.debug(f'MEET en ({tx:.0f},{ty:.0f}), '
                       f'slot {self.cong_idx}/{n}, anillo {ring:.0f}mm')
            self.request_position()

        elif cmd == 'CONGREGATION' and parts[1] == 'VIRTUAL':
            # Port de CONGREGATION|VIRTUAL del firmware: congregarse alrededor de
            # un PUNTO. Nadie difunde LEADER_POSITION, así que el slot se
            # recalcula con cada pose propia nueva (el punto es fijo).
            self.rw_budget_ms = 0.0
            self.cong_leader = 'VIRTUAL'
            self.virtual_target = (float(parts[2]), float(parts[3]))
            self.cong_idx = int(parts[4])
            self.cong_n = int(parts[5]) if len(parts) > 5 else 1
            self.slot = None
            self.slot_angle = None
            self.slot_radius = self.parking_dist
            self.staging_done = False
            self.nav.is_active = False
            self.debug(f'Congregación VIRTUAL en ({parts[2]},{parts[3]}), '
                       f'slot {self.cong_idx}/{self.cong_n}')
            self.request_position()

        elif cmd == 'CONGREGATION':
            self.rw_budget_ms = 0.0   # el random walk cede a la congregación
            self.virtual_target = None
            self.cong_leader = parts[1]
            self.cong_idx = int(parts[2])
            self.cong_n = int(parts[3]) if len(parts) > 3 else 1
            self.slot = None
            self.slot_angle = None
            self.slot_radius = self.parking_dist
            self.staging_done = False
            if self.cong_leader == self.robot_id:
                self.debug('Congregación: soy líder')
                self.request_position()
            else:
                self.debug(f'Congregación: slot {self.cong_idx}/{self.cong_n}')
                self.request_position()   # pose propia para el lado del slot

        elif cmd == 'LEADER_POSITION':
            if self.cong_leader and parts[1] == self.cong_leader \
               and parts[1] != self.robot_id:
                self.on_leader_position(float(parts[2]), float(parts[3]),
                                        float(parts[4]))

        elif cmd == 'FORMATION':
            # FORMATION|linea/cuna/circulo|líder|idx|n|[axis°] — mismo flujo
            # que CONGREGATION, solo cambia la fórmula del slot
            self.formation = parts[1]
            self.cong_leader = parts[2]
            self.cong_idx = int(parts[3])
            self.cong_n = int(parts[4])
            self.formation_axis = float(parts[5]) if len(parts) > 5 else 0.0
            self.slot = None
            self.slot_angle = None
            self.slot_radius = self.parking_dist
            self.staging_done = False
            if self.cong_leader == self.robot_id:
                self.debug(f'Formación {self.formation}: soy líder')
            else:
                self.debug(f'Formación {self.formation}: slot '
                           f'{self.cong_idx}/{self.cong_n}')
            self.request_position()

        elif cmd == 'DISPERSE':
            self.disperse_target = float(parts[1]) if len(parts) > 1 else 600.0
            self.disperse_settled = False
            self.disperse_blocked = 0
            self.disperse_dmin_hist = []
            self.debug(f'dispersión: separación objetivo '
                       f'{self.disperse_target:.0f}mm')
            self.request_position()

        elif cmd == 'NEIGHBOR_POSITIONS':
            self.neighbors = {}
            self.self_seen = None
            for item in parts[1].split(';'):
                rid, nx, ny = item.split(',')
                if rid != self.robot_id:
                    self.neighbors[rid] = (float(nx), float(ny))
                else:
                    # La pose propia SEGÚN ESTE BARRIDO. MEET la necesita aparte
                    # de self.pose: el reparto de slots solo da igual en todos
                    # los robots si todos parten del mismo insumo, y self.pose
                    # se refresca en un instante distinto en cada uno.
                    self.self_seen = (float(nx), float(ny))
            self.maybe_disperse_hop()

        elif cmd in ('CANCEL_CONGREGATION', 'ABORT_NAV', 'STOP'):
            if cmd == 'ABORT_NAV' and self.sampling:
                self.finish_sampling('abortado')
            self.cong_leader = None
            self.formation = None
            self.disperse_target = None
            self.search_color = None
            self.awaiting_color = False
            self.nav.is_active = False
            self.rw_budget_ms = 0.0
            self.queue.clear()
            self.stop_motors()
            self.state = 'IDLE'
            self.debug(f'{cmd} ejecutado')

        elif cmd == 'SEARCH_OBJECT':
            # Un SAMPLE o DECIDE en curso no sobrevive con la urna B de antes.
            self.sampling = None
            self.dec.reset()
            self.search_color = parts[1]
            gx = random.uniform(350, self.arena_w - 350)
            gy = random.uniform(350, self.arena_h - 350)
            self.nav.start(gx, gy)
            self.debug(f'buscando objeto {self.search_color} — '
                       f'patrulla → ({gx:.0f},{gy:.0f})')
            self.request_position()

        elif cmd == 'COLOR_RESPONSE' and self.sampling:
            # Clasificar, contar, informar y seguir patrullando siempre. Una
            # respuesta repetida (el reintento de COLOR_QUERY) no cuenta dos veces.
            if not self.awaiting_color:
                return
            self.awaiting_color = False
            color, s = parts[1], self.sampling
            if color == s['A']:
                s['nA'] += 1
                clase, urn = color, 0
            elif color == s['B']:
                s['nB'] += 1
                clase, urn = color, 1
            else:
                s['none'] += 1
                clase, urn = 'ninguno', -1
            self.debug(f'SAMPLE: color={color} → {clase}')
            self.report_sample(clase)
            if urn >= 0:
                self.decision_on_sample(urn)
            self.evade_and_resume()

        elif cmd == 'SAMPLE':
            seconds = SAMPLE_DEFAULT_S if len(parts) < 4 or parts[3] == '' \
                else to_int(parts[3])
            self.start_sampling(parts[1], parts[2], seconds, 'SAMPLE')

        elif cmd == 'DECIDE':
            # DECIDE|regla|colorA|colorB[|inicial[|segundos]]
            rule = parts[1]
            if rule not in ('dmvd', 'dmmd', 'dc'):
                self.send_base('DECIDE: RECHAZADO, la regla es dmvd, dmmd o dc')
                return
            a, b = parts[2], parts[3]
            inicial = parts[4] if len(parts) > 4 and parts[4] else 'azar'
            if inicial not in (a, b, 'azar'):
                self.send_base('DECIDE: RECHAZADO, la opinion inicial es colorA, '
                               'colorB o azar')
                return
            seconds = to_int(parts[5]) if len(parts) > 5 and parts[5] \
                else SAMPLE_DEFAULT_S
            if not self.start_sampling(a, b, seconds, 'DECIDE'):
                return
            self.dec.active = True
            self.dec.rule = rule
            self.dec.opinion = random.randrange(2) if inicial == 'azar' \
                else (0 if inicial == a else 1)
            self.decision_start_exploration()

        elif cmd == 'CP_CONFIG':
            key = parts[1] if len(parts) > 1 else ''
            val = parts[2] if len(parts) > 2 else ''
            ok = True
            if key == '':
                pass                                  # solo informar
            elif val == '':
                ok = False
            elif key == 'RANGE' and to_float(val) >= 0:
                self.cp['RANGE'] = to_float(val)
            elif key == 'LOSS' and 0 <= to_int(val) <= 100:
                self.cp['LOSS'] = to_int(val)
            elif key == 'DISS_MEAN' and to_float(val) > 0:
                self.cp['DISS_MEAN'] = to_float(val)
            elif key == 'EXPL_SAMPLES' and to_int(val) >= 1:
                self.cp['EXPL_SAMPLES'] = to_int(val)
            elif key == 'EXPL_MAX' and to_float(val) > 0:
                self.cp['EXPL_MAX'] = to_float(val)
            elif key == 'LISTEN' and val in ('0', '1'):
                self.cp['LISTEN'] = int(val)
            else:
                ok = False
            self.send_base(self.cp_config_line(ok))

        elif cmd == 'OPINION':
            # OPINION|id|x|y|color|calidad, de un robot que difunde. Lo filtra el
            # RECEPTOR: propio, pérdida simulada, alcance y urnas.
            d = self.dec
            if not d.active or (not d.disseminating and not self.cp['LISTEN']):
                return
            if parts[1] == self.robot_id:
                return
            if self.cp['LOSS'] > 0 and random.randrange(100) < self.cp['LOSS']:
                return
            if self.cp['RANGE'] > 0:
                x, y, _ = self.robot_pose()
                if math.hypot(to_float(parts[2]) - x,
                              to_float(parts[3]) - y) > self.cp['RANGE']:
                    return
            if parts[4] == self.sampling['A']:
                op = 0
            elif parts[4] == self.sampling['B']:
                op = 1
            else:
                return
            d.hear(to_int(parts[1]), op, to_float(parts[5]))

        elif cmd == 'COLOR_RESPONSE':
            self.awaiting_color = False
            color = parts[1]
            if self.search_color and color == self.search_color:
                # El objeto está ~160mm frente al robot (120 del sensor + radio)
                ex, ey, eth = self.ekf.pose() if self.ekf.initialized else (0, 0, 0)
                ox = ex + 160.0 * math.cos(math.radians(eth))
                oy = ey + 160.0 * math.sin(math.radians(eth))
                self.debug(f'🎯 OBJETO {color.upper()} ENCONTRADO en '
                           f'({ox:.0f},{oy:.0f})')
                self.send_base(f'OBJECT_FOUND|{self.robot_id}|{ox:.0f}|{oy:.0f}'
                               f'|{color}')
                self.search_color = None
                self.nav.is_active = False
                self.queue.clear()
                self.stop_motors()
            else:
                self.debug(f'candidato es "{color}" — no es '
                           f'{self.search_color}; evado y sigo')
                self.queue = [('MOVE', -80.0), ('TURN', 60.0), ('MOVE', 120.0)]
                self.start_next()

        elif cmd == 'EKF_NAV':
            self.ekf_nav = parts[1] == '1'
            self.debug(f'nav con pose {"EKF" if self.ekf_nav else "ArUco"}')

        elif cmd == 'NAV_CONFIG' and parts[1] == 'PARKING_DIST':
            self.parking_dist = float(parts[2])
            self.debug(f'parking={self.parking_dist:.0f}mm')

        elif cmd == 'NAV_CONFIG' and parts[1] == 'AVOID':
            self.avoid_mode = 'prop' if parts[2] == 'prop' else 'binary'
            self.debug(f'evasión={self.avoid_mode}')

        elif cmd == 'NAV_CONFIG' and parts[1] == 'ARENA':
            self.arena_w, self.arena_h = float(parts[2]), float(parts[3])
            self.debug(f'arena={self.arena_w:.0f}x{self.arena_h:.0f}mm')

        elif cmd == 'NAV_CONFIG' and parts[1] == 'IR_RANGE':
            self.ir_range = float(parts[2])
            self.debug(f'ir_range={self.ir_range:.2f}m')

        elif cmd == 'NAV_CONFIG' and parts[1] == 'PROP':
            # NAV_CONFIG|PROP|k_side|k_front|horizonte_m
            self.prop_k_side = float(parts[2])
            self.prop_k_front = float(parts[3])
            self.avoid_horizon = float(parts[4])
            self.debug(f'prop k_side={self.prop_k_side:.0f} '
                       f'k_front={self.prop_k_front:.0f} '
                       f'horizonte={self.avoid_horizon:.2f}m')

        elif cmd == 'GET_STATUS':
            self.send_base(self.status_line())

        elif cmd == 'WAIT':
            # HandleMovementCommand: el argumento va en SEGUNDOS.
            self.queue.append(('WAIT', float(parts[1]) * 1000.0))
            if self.state == 'IDLE':
                self.start_next()

        elif cmd == 'MESSAGE_BASE':
            self.queue.append(('MESSAGE_BASE', float(parts[1])))
            if self.state == 'IDLE':
                self.start_next()

        elif cmd == 'CONFIG':
            # CONFIG|START|<broadcast> es el arranque de sesión de la base.
            if parts[1] == 'START':
                self.full_reset()
                self.send_base('CONFIG|RECEIVED')
            elif parts[1] == 'DEBUG':
                self.send_base('Modo debug activado' if parts[2] != '0'
                               else 'Modo debug desactivado')

        elif cmd == 'RESET':
            # El firmware hace ESP.restart(); un controller de Webots no puede
            # reiniciarse, así que lo más cercano es volver al estado de arranque.
            self.full_reset()
            self.debug('RESET: estado reiniciado (la sim no re-arranca el proceso)')

        elif cmd == 'CLEAR_EVASION':
            self.clear_evasion(hard=True)
            self.debug('Sistema de evasión reseteado')

        elif cmd == 'RESET_EVASION':
            self.clear_evasion(hard=False)
            self.debug('✅ Sistema de evasión reseteado manualmente')

        elif cmd == 'SENSOR_MASK':
            canal = {'L': 'left', 'C': 'front', 'R': 'right'}.get(parts[1])
            if canal:
                self.mask[canal] = parts[2] != '0'
            self.send_base(f'SENSOR_MASK: L={int(self.mask["left"])} '
                           f'R={int(self.mask["right"])} '
                           f'C={int(self.mask["front"])} (1=ignorado)')

        elif cmd == 'SENSOR_THRESHOLD':
            # Se guarda y se informa como en el firmware, pero NO cambia la
            # detección: el central de la sim dispara por distancia, no por la
            # proximidad cruda del APDS que este umbral compara.
            if parts[1] == 'C' and 0 <= int(parts[2]) <= 255:
                self.central_thr = int(parts[2])
                guardado = ' (guardado)' if len(parts) > 3 and parts[3] == 'SAVE' else ''
                self.send_base(f'SENSOR_THRESHOLD: C={self.central_thr}{guardado}')

        elif cmd == 'GET_YAW':
            # El firmware informa yaw, si la IMU respondió, y la gravedad medida.
            # En la sim el gyro siempre está y la gravedad es la nominal.
            self.send_base(f'YAW|{self.yaw:.2f}|1|9.807')

        elif cmd == 'PID':
            self.pid = tuple(float(v) for v in parts[1:4])
            guardado = len(parts) > 4 and parts[4] == 'SAVE'
            self.send_base(
                f'PID modificado{" y GUARDADO" if guardado else " temporalmente"}: '
                f'Kp={self.pid[0]:.2f} Ki={self.pid[1]:.2f} Kd={self.pid[2]:.3f}')

        elif cmd == 'KFPID':
            self.kf_pid = tuple(float(v) for v in parts[1:4])
            self.send_base('Filtro de kalman modificado')

        elif cmd == 'SETPPR':
            ppr = float(parts[1])
            if 100 < ppr < 5000:
                self.ppr = ppr
                guardado = len(parts) > 2 and parts[2] == 'SAVE'
                self.send_base(
                    f'PPR modificado{" y GUARDADO" if guardado else " temporalmente"}: '
                    f'{ppr:.2f} (Robot ID: {self.robot_id})')
            else:
                self.send_base('Error: PPR debe estar entre 100-5000')

        elif cmd == 'GETPPR':
            self.send_base(f'Robot {self.robot_id} - PPR actual: {self.ppr:.2f}, '
                           f'Chip ID: SIM')

        elif cmd == 'COUNT_MESSAGE':
            self.count_messages += 1

        elif cmd == 'SEND_COUNT_MESSAGE':
            self.send_base(f'Robot ID: {self.robot_id}, '
                           f'Total messages: {self.count_messages}')

        elif cmd == 'OBSTACLE_DETECTED':
            # Un compañero avisa que ÉL es lo que tengo enfrente: no es un
            # obstáculo fijo, alcanza con esperar a que se aparte.
            self.robot_detected = parts[1]

    # ── Loop principal ───────────────────────────────────────────────────────
    def run(self):
        self.debug(f'{self.name} listo en puerto {6060 + int(self.robot_id)}')
        while self.robot.step(self.dt) != -1:
            self.sensor_tick()
            self.motion_tick()
            try:
                while True:
                    data, _ = self.sock.recvfrom(512)
                    texto = data.decode().strip()
                    # El firmware no se cae con un comando mal formado: un
                    # argumento que falta le llega como "" y toInt() da 0. Acá
                    # 'RANDOMW' a secas mataba el controlador (2026-10-06).
                    try:
                        self.handle(texto)
                    except (IndexError, ValueError) as e:
                        self.debug(f'comando mal formado, ignorado: {texto!r} ({e})')
            except BlockingIOError:
                pass
            # Cámara muda + EKF_NAV activo → seguir a ciegas con la pose EKF
            # (el comportamiento objetivo del GT semi-continuo del Bloque A)
            if self.nav.is_active and self.ekf_nav and self.waiting_pos \
               and self.state == 'IDLE' and self.ekf.initialized \
               and self.now_ms() - self.last_request > 1000:
                self.waiting_pos = False
                self.debug('sin cámara — continuando con pose EKF')
                self.nav_step(self.ekf.pose())
            # Reintento de posición (como el firmware, cada 3s)
            elif self.nav.is_active and self.waiting_pos \
                    and self.now_ms() - self.last_request > 3000:
                self.request_position()
            # Reloj de DECIDE y fin del muestreo por tiempo. Una aproximación o
            # una consulta de color en curso termina primero, como en el
            # firmware (la muestra cuenta y después cierra).
            self.decision_tick()
            if self.sampling and self.now_ms() >= self.sampling['end_ms'] \
                    and self.state != 'APPROACH' and not self.awaiting_color:
                self.finish_sampling('tiempo')
            # Reintento de COLOR_QUERY si la respuesta se perdió
            if self.awaiting_color and self.now_ms() - self.approach_start > 2500:
                self.approach_start = self.now_ms()
                self.send_base('COLOR_QUERY')
            # Telemetría pasiva del EKF, 2Hz — mismo nombre, mismo orden y misma
            # cadencia que el firmware (estados.ino, ekfReportInterval=500ms).
            # Antes esto mandaba 'EKFPOSE|<id>|x|y|θ', que la Base no parsea: el
            # id sobra porque la identidad la da el peer UDP, y con otro nombre
            # las columnas ekf_* del PositionLog quedaban vacías en toda corrida
            # simulada — o sea que analyze_logs.py --ekf, la herramienta con la
            # que se juzga el EKF, no corría sobre la sim.
            if self.ekf.initialized \
               and self.now_ms() - self.last_ekfpose > 500:
                self.last_ekfpose = self.now_ms()
                ex, ey, eth = self.ekf.pose()
                self.send_base(f'EKF_POSE|{ex:.1f}|{ey:.1f}|{eth:.1f}'
                               f'|{self.ekf.pos_sigma():.0f}|{self.ekf.acc_dist:.0f}')


if __name__ == '__main__':
    if os.environ.get('ATTABOT_REAL') == '1':
        from attabot_real import AttabotReal
        AttabotReal(load_profile).run()
    else:
        AttabotFirmware().run()
