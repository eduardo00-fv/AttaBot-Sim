#!/usr/bin/env python3
"""Genera webots/protos/AttaBot.proto con la forma real del chasis.

La planta sale del contorno de la tapa-marcador (mismo contorno que las placas
de acrilico de 3 mm), leido del DXF del repo del robot. El resto de las medidas
vienen de los planos de corte, de las vistas del informe de Francisco Aguilera
(fig. 4.2 y 4.4) y del firmware; cada constante dice de donde salio.

Tambien genera las texturas ArUco (DICT_4X4_50) de la tapa en
webots/protos/textures/. La textura es solo visual: la camara de la sim toma la
pose del eje desde el supervisor, no detecta marcadores.

Uso:
    python3 tools/gen_proto_attabot.py [--dxf RUTA] [--ids 0-15]

Requiere ezdxf y opencv-python (cv2.aruco).
"""
import argparse
import math
import os
from collections import defaultdict

import cv2
import ezdxf
from ezdxf import bbox

AQUI = os.path.dirname(os.path.abspath(__file__))
PROTOS = os.path.join(AQUI, '..', 'webots', 'protos')
DXF_TAPA = os.path.expanduser(
    '~/Proyectos/attabot/Atta-Bot-P_ed/Chassis/2D_Files/tapaMarcador_blanca_1.5mm.DXF')

# ── Medidas (mm salvo que se diga) ───────────────────────────────────────────
# Eje de ruedas detras de la punta del frente (arco). Placa base de 3 mm: el
# recorte de rueda mide 40 mm y esta centrado a 43 mm de la punta; la vista
# lateral del informe da lo mismo.
EJE_DESDE_PUNTA = 43.0
# Alto: placa base a ~14.6 mm del piso (vista lateral), tapa superior de 3 mm
# arriba a ~79 mm (el informe da 82 mm de alto total). Encima, la tapa-marcador:
# acrilico blanco de 1.5 mm + cuadrado negro de 1.5 mm.
Z_PISO_BASE = 14.6
Z_TAPA_SUP = 79.0
E_BLANCA = 1.5
E_NEGRA = 1.5
# Cuadrado ArUco de 76 mm, centrado en x = 49.69 y de y = 24.6 a 100.6 en las
# coordenadas del DXF de la tapa (punta del arco en y ~ 0).
LADO_MARCADOR = 76.0
MARCADOR_DXF = (49.69, 62.6)
# Ruedas N20: diametro 44.5 (firmware wheelDiameterMm), trocha 83
# (centerToWheelDistance 41.5), ancho ~18 (vista superior).
R_RUEDA = 22.25
MEDIA_TROCHA = 41.5
ANCHO_RUEDA = 18.0
# La rueda CHOCA con un disco angosto, no con los 18 mm que se ven: Webots (ODE)
# apoya el cilindro en su borde exterior, y con 18 mm la trocha efectiva era
# 41.5 + 9 = 50.5 mm y cada giro salia ~17.6 % corto respecto de la cinematica
# (medido 2026-12-18: 737 grados por encoders, 607 por gyro y por la pose real).
# Con 2 mm quedaba 2.3 % corto; con 0.5 mm, 0.4 % en el giro y 0.3 % en recta.
# El proto cilindrico (ruedas de 8 mm) giraba ~9 % corto por lo mismo.
ANCHO_CONTACTO = 0.5
# Una sola ball caster atras, a ~12 mm del borde trasero (vista lateral).
CASTER_X = -52.0
R_CASTER = 6.0
# Masa del informe: 455.3 g. Bateria abajo y atras: centro de masa detras del
# eje, sin eso el robot se cae hacia adelante (no hay apoyo delantero).
MASA_TOTAL = 0.455
MASA_RUEDA = 0.012
CDM = (-12.0, 0.0, 35.0)
# Sensores (fig. 4.4). Frente: APDS9960 en la punta, mirando al frente.
# Costados: HW-488 a +-29 mm, ~21 mm detras de la punta, eje a +-32 grados
# hacia afuera (cono de 70 grados; entre los bordes exteriores dan ~135).
IR_FRENTE = (EJE_DESDE_PUNTA, 0.0, 55.0)
IR_LADO = (EJE_DESDE_PUNTA - 21.0, 29.0, 50.0)
IR_LADO_ANG = 32.0
# Colision: el contorno se aproxima por dentro con cajas en franjas de este
# ancho (error maximo ~2 mm en las esquinas traseras).
FRANJA = 10.0


def contorno_tapa(ruta):
    """Devuelve el contorno exterior de la tapa como lista de (x, y) del DXF."""
    msp = ezdxf.readfile(ruta).modelspace()
    ents = [e for e in msp if e.dxftype() in ('LINE', 'ARC', 'SPLINE')]

    def extremos(e):
        t = e.dxftype()
        if t == 'LINE':
            return e.dxf.start, e.dxf.end
        if t == 'ARC':
            return e.start_point, e.end_point
        pts = list(e.control_points) or list(e.fit_points)
        return pts[0], pts[-1]

    def clave(p):
        return (round(p[0], 2), round(p[1], 2))

    # Componentes conexas por extremos compartidos; la exterior es la mas grande.
    par = list(range(len(ents)))

    def raiz(i):
        while par[i] != i:
            par[i] = par[par[i]]
            i = par[i]
        return i
    por_punto = defaultdict(list)
    for i, e in enumerate(ents):
        for p in extremos(e):
            por_punto[clave(p)].append(i)
    for idx in por_punto.values():
        for j in idx[1:]:
            par[raiz(j)] = raiz(idx[0])
    comps = defaultdict(list)
    for i in range(len(ents)):
        comps[raiz(i)].append(ents[i])
    exterior = max(comps.values(),
                   key=lambda c: bbox.extents(c).size.x * bbox.extents(c).size.y)

    # Encadenar las entidades en orden, aplanando arcos y splines.
    tramos = [[(v.x, v.y) for v in
               ((e.dxf.start, e.dxf.end) if e.dxftype() == 'LINE' else e.flattening(0.2))]
              for e in exterior]
    poli = tramos.pop(0)
    while tramos:
        fin = poli[-1]
        k, invertir = min(
            ((k, inv) for k in range(len(tramos)) for inv in (False, True)),
            key=lambda ki: math.dist(fin, tramos[ki[0]][-1 if ki[1] else 0]))
        t = tramos.pop(k)
        if invertir:
            t = t[::-1]
        poli.extend(t[1:])
    # Sin puntos repetidos ni colineales de mas.
    limpio = []
    for p in poli:
        if not limpio or math.dist(p, limpio[-1]) > 0.3:
            limpio.append(p)
    if math.dist(limpio[0], limpio[-1]) < 0.3:
        limpio.pop()
    return limpio


def a_robot(poli_dxf):
    """DXF (punta del arco abajo) -> marco del robot: x adelante, y izquierda, m."""
    y_punta = min(p[1] for p in poli_dxf)
    xs = [p[0] for p in poli_dxf]
    x_medio = (min(xs) + max(xs)) / 2
    pts = [((EJE_DESDE_PUNTA - (y - y_punta)) / 1000, (x - x_medio) / 1000)
           for x, y in poli_dxf]
    # Antihorario visto desde arriba (normales hacia afuera).
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    if area < 0:
        pts.reverse()
    marcador = ((EJE_DESDE_PUNTA - (MARCADOR_DXF[1] - y_punta)) / 1000,
                (MARCADOR_DXF[0] - x_medio) / 1000)
    return pts, marcador


def prisma(pts, z0, z1):
    """IndexedFaceSet de un prisma recto con base pts entre z0 y z1."""
    n = len(pts)
    coords = [(x, y, z0) for x, y in pts] + [(x, y, z1) for x, y in pts]
    caras = [list(range(n - 1, -1, -1)), list(range(n, 2 * n))]
    for i in range(n):
        j = (i + 1) % n
        caras.append([i, j, n + j, n + i])
    c = ', '.join(f'{x:.5f} {y:.5f} {z:.5f}' for x, y, z in coords)
    f = ' '.join(' '.join(map(str, cara)) + ' -1' for cara in caras)
    return (f'IndexedFaceSet {{\n'
            f'              coord Coordinate {{ point [ {c} ] }}\n'
            f'              coordIndex [ {f} ]\n'
            f'              creaseAngle 0.5\n'
            f'            }}')


def cajas_colision(pts, z0, z1):
    """Aproxima el contorno (convexo) por dentro con cajas en franjas de y."""
    ys = [p[1] for p in pts]
    ymin, ymax = min(ys), max(ys)
    n = max(1, round((ymax - ymin) * 1000 / FRANJA))
    paso = (ymax - ymin) / n

    def rango_x(y):
        cortes = []
        for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
            if (y1 - y) * (y2 - y) <= 0 and y1 != y2:
                cortes.append(x1 + (y - y1) * (x2 - x1) / (y2 - y1))
        return min(cortes), max(cortes)

    cajas = []
    for k in range(n):
        ya, yb = ymin + k * paso + 1e-6, ymin + (k + 1) * paso - 1e-6
        muestras = [rango_x(ya + (yb - ya) * t / 8) for t in range(9)]
        xa = max(m[0] for m in muestras)
        xb = min(m[1] for m in muestras)
        cajas.append(((xa + xb) / 2, (ya + yb) / 2, (z0 + z1) / 2,
                      xb - xa, yb - ya, z1 - z0))
    return cajas


def texturas(ids):
    os.makedirs(os.path.join(PROTOS, 'textures'), exist_ok=True)
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for i in ids:
        # 256 px (Webots pide potencia de dos), sin margen: el margen blanco es la tapa.
        img = cv2.aruco.generateImageMarker(dic, i, 256)
        cv2.imwrite(os.path.join(PROTOS, 'textures', f'aruco_{i}.png'), img)


def rueda(lado, signo):
    y = signo * MEDIA_TROCHA / 1000
    r, a = R_RUEDA / 1000, ANCHO_RUEDA / 1000
    ac = ANCHO_CONTACTO / 1000
    return f'''      HingeJoint {{
        jointParameters HingeJointParameters {{
          axis 0 1 0
          anchor 0 {y:.4f} {r:.5f}
        }}
        device [
          RotationalMotor {{ name "{lado} wheel motor" maxVelocity 25 }}
          PositionSensor {{ name "{lado} wheel sensor" }}
        ]
        endPoint Solid {{
          translation 0 {y:.4f} {r:.5f}
          rotation 1 0 0 -1.5708
          name "{lado} wheel"
          contactMaterial "attabot_wheel"
          children [
            Shape {{
              appearance PBRAppearance {{ baseColor 0.12 0.12 0.12 roughness 0.9 metalness 0 }}
              geometry Cylinder {{ radius {r:.5f} height {a:.4f} }}
            }}
            Shape {{
              appearance PBRAppearance {{ baseColor 0.55 0.85 0.9 roughness 0.6 metalness 0 }}
              geometry Cylinder {{ radius {r * 0.62:.5f} height {a + 0.0004:.4f} }}
            }}
          ]
          boundingObject Cylinder {{ radius {r:.5f} height {ac:.4f} }}
          physics Physics {{ density -1 mass {MASA_RUEDA} }}
        }}
      }}'''


def sensor(nombre, x, y, z, ang):
    rot = f'\n        rotation 0 0 1 {math.radians(ang):.4f}' if ang else ''
    return f'''      DistanceSensor {{
        name "{nombre}"
        translation {x / 1000:.4f} {y / 1000:.4f} {z / 1000:.4f}{rot}
        lookupTable [ 0 0 0.02, 0.7 0.7 0.02 ]
        numberOfRays 2
        aperture 0.5
      }}'''


def proto(pts, marcador, ids):
    z0, z1 = Z_PISO_BASE / 1000, Z_TAPA_SUP / 1000
    zb = z1 + E_BLANCA / 1000
    zn = zb + E_NEGRA / 1000
    mx, my = marcador
    h = LADO_MARCADOR / 2000
    cuadrado = [(mx - h, my - h), (mx + h, my - h), (mx + h, my + h), (mx - h, my + h)]
    # La textura: derecha de la imagen = frente del robot (+x), arriba = izquierda
    # (+y). Asi el +x del marcador apunta al frente, como en la tapa real.
    quad = ', '.join(f'{x:.5f} {y:.5f} {zn + 0.0001:.5f}' for x, y in cuadrado)
    cajas = '\n'.join(
        f'''        Pose {{
          translation {cx:.5f} {cy:.5f} {cz:.5f}
          children [ Box {{ size {sx:.5f} {sy:.5f} {sz:.5f} }} ]
        }}''' for cx, cy, cz, sx, sy, sz in cajas_colision(pts, z0, zn))
    largo = (max(p[0] for p in pts) - min(p[0] for p in pts)) * 1000
    ancho = (max(p[1] for p in pts) - min(p[1] for p in pts)) * 1000
    return f'''#VRML_SIM R2025a utf8
# template language: javascript
# AttaBot — robot diferencial del enjambre, con la forma del chasis real.
# GENERADO por tools/gen_proto_attabot.py a partir del DXF de la tapa-marcador
# (Atta-Bot-P_ed/Chassis/2D_Files): no editar a mano, regenerar.
#   planta {largo:.1f} x {ancho:.1f} mm, frente en arco; eje de ruedas a {EJE_DESDE_PUNTA:g} mm de la punta;
#   una ball caster atras; ruedas Ø{2 * R_RUEDA:g} mm a ±{MEDIA_TROCHA:g} mm; tapa con ArUco de {LADO_MARCADOR:g} mm
#   cuyo centro queda {-mx * 1000:.1f} mm detras del eje (medido en el lab: 16).
#   Sensores: "ir front" = APDS9960 en la punta; "ir left/right" = HW-488 a ±{IR_LADO_ANG:g}°.
# El origen del robot es el centro del eje sobre el piso (lo que publica la Base).
# customData = id del robot ("1", "2", ...): puerto UDP (6060+id) y textura ArUco.
# El modelo cilindrico anterior sigue en AttaBotCilindro.proto.

PROTO AttaBot [
  field SFVec3f    translation  0 0 0
  field SFRotation rotation     0 0 1 0
  field SFString   name         "Atta_1"
  field SFString   customData   "1"
  field SFString   controller   "attabot_firmware"
  field SFColor    bodyColor    0.8 0.42 0.22
]
{{
  %< const id = parseInt(fields.customData.value); >%
  %< const tex = (id >= {min(ids)} && id <= {max(ids)}) ? id : {min(ids)}; >%
  Robot {{
    translation IS translation
    rotation IS rotation
    name IS name
    customData IS customData
    controller IS controller
    children [
      # ── Cuerpo: placas y paredes de acrilico ────────────────────────────
      Shape {{
        appearance PBRAppearance {{
          baseColor IS bodyColor
          roughness 0.4
          metalness 0
        }}
        geometry {prisma(pts, z0, z1)}
      }}
      # ── Tapa-marcador: acrilico blanco + cuadrado negro de {LADO_MARCADOR:g} mm ─
      Shape {{
        appearance PBRAppearance {{ baseColor 0.95 0.95 0.95 roughness 0.5 metalness 0 }}
        geometry {prisma(pts, z1, zb)}
      }}
      Shape {{
        appearance PBRAppearance {{ baseColor 0.03 0.03 0.03 roughness 0.6 metalness 0 }}
        geometry {prisma(cuadrado, zb, zn)}
      }}
      Shape {{
        appearance Appearance {{
          texture ImageTexture {{
            url [ "textures/aruco_%<= tex >%.png" ]
            filtering 0
          }}
        }}
        geometry IndexedFaceSet {{
          coord Coordinate {{ point [ {quad} ] }}
          texCoord TextureCoordinate {{ point [ 0 1, 0 0, 1 0, 1 1 ] }}
          coordIndex [ 0 1 2 3 -1 ]
          texCoordIndex [ 0 1 2 3 -1 ]
        }}
      }}
      # ── Ruedas (izquierda +y, derecha -y) ───────────────────────────────
{rueda('left', 1)}
{rueda('right', -1)}
      # ── Ball caster trasera (visual; el contacto esta en el boundingObject)
      Pose {{
        translation {CASTER_X / 1000:.4f} 0 {R_CASTER / 1000:.4f}
        children [
          Shape {{
            appearance PBRAppearance {{ baseColor 0.7 0.7 0.72 roughness 0.3 metalness 0.8 }}
            geometry Sphere {{ radius {R_CASTER / 1000:.4f} subdivision 2 }}
          }}
        ]
      }}
      # ── Sensores de obstaculo ───────────────────────────────────────────
{sensor('ir front', *IR_FRENTE, 0)}
{sensor('ir left', IR_LADO[0], IR_LADO[1], IR_LADO[2], IR_LADO_ANG)}
{sensor('ir right', IR_LADO[0], -IR_LADO[1], IR_LADO[2], -IR_LADO_ANG)}
      # ── IMU ─────────────────────────────────────────────────────────────
      Gyro {{ name "gyro" }}
    ]
    # Cuerpo (cajas por dentro del contorno) + caster de baja friccion.
    boundingObject Group {{
      children [
{cajas}
        Pose {{
          translation {CASTER_X / 1000:.4f} 0 {R_CASTER / 1000:.4f}
          children [ Sphere {{ radius {R_CASTER / 1000:.4f} }} ]
        }}
      ]
    }}
    contactMaterial "attabot_body"
    physics Physics {{
      density -1
      mass {MASA_TOTAL - 2 * MASA_RUEDA:.3f}
      centerOfMass [ {CDM[0] / 1000:.4f} {CDM[1] / 1000:.4f} {CDM[2] / 1000:.4f} ]
    }}
  }}
}}
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--dxf', default=DXF_TAPA)
    ap.add_argument('--ids', default='0-15', help='rango de IDs con textura, p. ej. 0-15')
    a = ap.parse_args()
    i0, i1 = (int(v) for v in a.ids.split('-'))
    ids = list(range(i0, i1 + 1))
    pts, marcador = a_robot(contorno_tapa(a.dxf))
    texturas(ids)
    with open(os.path.join(PROTOS, 'AttaBot.proto'), 'w') as f:
        f.write(proto(pts, marcador, ids))
    print(f'{len(pts)} vertices; marcador en x={marcador[0] * 1000:.1f} mm, '
          f'y={marcador[1] * 1000:.1f} mm del eje; texturas {i0}-{i1}')


if __name__ == '__main__':
    main()
