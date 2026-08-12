# Referencia de comandos — firmware simulado (Webots)

Capturado el **2026-08-12** contra `webots/worlds/attabot.wbt` (4 robots, arena
2.40 × 1.55 m) con `base_camera.py` haciendo de base. Las respuestas son las que
el robot **simulado** manda de vuelta; están hechas para coincidir carácter por
carácter con las del firmware real (`Controller/AttaBot/comandos.ino`), de modo
que `ir_check.py`, la consola y el agente parseen igual la sim que el hardware.

Los clips viven en `videos/comandos/`, que **no se versiona** (todo `videos/`
está en .gitignore). Para regenerarlos:
`python3 tools/grabar_clips.py [NOMBRE ...]` — sin argumentos rehace todos, y
cada clip es un arranque limpio de Webots.

El grabador encuadra con una cámara **cenital**, parecida a la ArUco del lab, y
**restaura el `Viewpoint` original del mundo** al terminar: trabajar a mano en
Webots no cambia.

Tres trampas del flatpak que el script ya sortea y conviene no volver a pisar:

1. Webots tiene acceso **solo a `home`**. Un destino en `/tmp` hace que informe
   «VIDEO LISTO» y **no escriba archivo**.
2. `pkill -f com.cyberbotics.webots` **se mata a sí mismo** (su propia línea de
   comando contiene el patrón) y deja la instancia viva con los puertos
   6060-6064 tomados; el arranque siguiente muere con `status: 1`. Va
   `flatpak kill`.
3. El `fieldOfView` del `Viewpoint` es el **horizontal**, no el vertical, y la
   orientación cenital son **dos** giros compuestos (mirar abajo + roll). Con
   ángulo 0 el cuadro sale todo azul de cielo; con un solo giro, la arena sale
   de pie y recortada.

---

## Comandos con comportamiento visible (video)

Grabados a 1280×720, ritmo real (`--mode=realtime`).

| Comando | Clip | Dur. | Qué se ve |
|---|---|---|---|
| `MOVE\|mm` | `MOVE.mp4` | 8,0 s | avance recto de 500 mm |
| `TURN\|deg` | `TURN.mp4` | 8,9 s | giro de 90° en el lugar, con la corrección iterativa por IMU |
| `WAIT\|s` | `WAIT.mp4` | 15,2 s | avanza, se detiene 4 s, vuelve a avanzar |
| `RANDOMW\|s` | `RANDOMW.mp4` | 27,2 s | caminata aleatoria con las tablas de ángulo/avance del firmware |
| `GT (POSITIONGT)\|x\|y` | `GT.mp4` | 29,6 s | navegación reactiva por segmentos; llegó a (1762, 994) contra el objetivo (1800, 1000) |
| `ABORT_NAV` | `ABORT_NAV.mp4` | 15,3 s | la misma navegación, cortada en seco a mitad de camino (nunca aparece «NAV: llegó») |
| `CONGREGATION` | `CONGREGATION.mp4` | 43,2 s | los 4 robots se agrupan en el anillo del líder; el seguidor 3 recalcula su parking al ir llegando `LEADER_POSITION` |
| *(referencia)* | `EVASION.mp4` | ~32 s | mismo recorrido con los sensores sanos: detecta la caja y la rodea |
| `SENSOR_MASK\|L/C/R\|1` | `SENSOR_MASK.mp4` | ~32 s | mismo recorrido con los tres canales enmascarados: queda ciego y embiste la caja |

Los dos últimos son un **par comparativo** y hay que mirarlos juntos: el robot 1
sale de (300, 300) hacia (1900, 300) y la caja «obstacle box 3» está en
(1600, 300), justo sobre su eje. Lo único que cambia entre los dos clips es la
máscara. Lo que dicen los logs:

```
EVASION      DEBUG: ID: 1, DEADLOCK (3 evasiones) — escape comprometido +95°
             DEBUG: ID: 1, NAV: llegó a (1868.6,333.6)

SENSOR_MASK  [1] SENSOR_MASK: L=1 R=1 C=1 (1=ignorado)
             DEBUG: ID: 1, GT iniciado: goal=(1900,300)
             (ninguna evasión · nunca aparece «NAV: llegó»)
```

> **Dos intentos fallidos antes de este, que valen como advertencia:**
>
> 1. Con `RANDOMW` y el IR derecho enmascarado, la caminata aleatoria no se
>    cruzó con ningún obstáculo — cero eventos de evasión en el log. El video
>    mostraba la máscara aplicada y ningún efecto. De ahí el recorrido
>    determinista contra la caja.
> 2. Con el recorrido determinista pero enmascarando **solo el central**, los
>    dos clips salieron idénticos (ambos con deadlock a las 3 evasiones, ambos
>    llegando). La caja es ancha y los IR laterales la siguen viendo, así que
>    el robot evade igual. La máscara **sí** funciona —`read_ir` devuelve libre
>    ese canal— pero con esa geometría no es observable. Por eso el clip
>    enmascara L, C y R.

## Comandos sin nada que filmar (solo respuesta)

Un video de estos sería un robot quieto. La referencia útil es la respuesta:

```
→ 1.GET_STATUS
[1] STATUS|ID:1|State:4|NAV:0|Evading:0|Obs:0|Sensors:L0-C0-R0|Prox:-1|Thr:2
    |Mask:L0-C0-R0|Pos:(295.4,336.0,358.9)|Goal:(0.0,0.0)|Yaw:0.0|IMU:1
    |EKF:(304,304,360)|Cal:(ppr=550.00,yaw_s=1.0000)|EkfNav:0

→ 1.SENSOR_MASK|R|1
[1] SENSOR_MASK: L=0 R=1 C=0 (1=ignorado)

→ 1.SENSOR_THRESHOLD|C|25|SAVE
[1] SENSOR_THRESHOLD: C=25 (guardado)

→ 1.GET_YAW
[1] YAW|0.00|1|9.807

→ 1.SETPPR|612|SAVE
[1] PPR modificado y GUARDADO: 612.00 (Robot ID: 1)

→ 1.GETPPR
[1] Robot 1 - PPR actual: 612.00, Chip ID: SIM

→ 2.COUNT_MESSAGE ×3  ·  2.SEND_COUNT_MESSAGE
[2] Robot ID: 2, Total messages: 3

→ BROADCAST.CONFIG|START|255.255.255.255
[2] CONFIG|RECEIVED     [4] CONFIG|RECEIVED
[3] CONFIG|RECEIVED     [1] CONFIG|RECEIVED
```

Faltan de esa lista `PID`, `KFPID` y `RESET`, que responden igual que el
firmware (`PID modificado…`, `Filtro de kalman modificado`).

### El detalle que importa de ese `STATUS`

Nadie había mandado `REQUEST_POSITION` y aun así el robot informa
`Pos:(295.4,336.0,358.9)` y `EKF:(304,304,360)` — su posición real de arranque
(300, 300) con el jitter de ArUco. Esa es la prueba de que **el push de `POSE` a
20 Hz funciona**: la base empuja la pose sin que nadie la pida, y eso inicializa
y corrige el EKF. Antes de este cambio el campo habría dicho `Pos:(0.0,0.0,0.0)`
hasta el primer `REQUEST_POSITION`, que en el lab tarda entre 15 y 23 s.

`Prox:-1` es deliberado: el firmware informa ahí la proximidad cruda del
APDS9960 (0..255) y la sim no modela ese sensor — mide distancia. Se respeta el
formato y el valor dice honestamente «no lo tengo».

Tras `CONFIG|START` sobreviven `Thr:25`, `Mask:L0-C0-R1` y `ppr=612.00`. Es
correcto: `HandleConfig` limpia navegación, congregación y EKF, pero **no** toca
máscaras, umbral ni calibración.

## No portados

| Comando | Por qué |
|---|---|
| `CHECK_OBSTACLE` | necesita `IsRobotObstacle` + el estado `IDENTIFY_OBSTACLE`. Es la única brecha de comportamiento que queda |
| `SELFTEST` | diagnóstico de motor/encoder muerto; en una sim ideal siempre pasa |
| `COLOR_READ` | devuelve RGBC crudo del APDS; la sim recibe el color como etiqueta |

`MEET`, `DISPERSE` y `FORMATION` **sí** están portados, pero no se pueden filmar
con `base_camera` sola: dependen del broadcast `NEIGHBOR_POSITIONS` a 1 Hz, que
lo emite la Base real (`AttaBot_Base.py --sim`).
