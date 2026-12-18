#!/usr/bin/env bash
# Levanta el contenedor de ROS 2 Jazzy con GPU Intel y X11 via XWayland.
#
#   ./run.sh              -> shell interactiva
#   ./run.sh rviz2        -> corre un comando y sale
#   LIBGL_ALWAYS_SOFTWARE=1 ./run.sh rviz2   -> fuerza llvmpipe si falla la GPU
set -euo pipefail

IMAGE=attabot-ros2:jazzy
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# El repo del robot vive al lado de este (~/Proyectos/attabot/).
ROBOT_REPO="$(cd "${REPO_ROOT}/.." && pwd)/Atta-Bot-P_ed"

if ! docker image inspect "${IMAGE}" >/dev/null 2>&1; then
    echo "Falta la imagen ${IMAGE}. Construila con:"
    echo "    docker build -t ${IMAGE} ${REPO_ROOT}/ros2"
    exit 1
fi

# La sesion es Wayland; las apps X11 del contenedor entran por XWayland.
# Se abre el acceso local y se revierte al salir.
if command -v xhost >/dev/null 2>&1; then
    xhost +local: >/dev/null
    trap 'xhost -local: >/dev/null 2>&1 || true' EXIT
fi

# El repo del robot es opcional: solo se monta si existe. De ahi sale
# configSystem.json, que le dice al puente en que puerto escuchar.
robot_mount=()
if [ -d "${ROBOT_REPO}" ]; then
    robot_mount=(-v "${ROBOT_REPO}:/ws/Atta-Bot-P_ed")
fi

# -it solo si hay terminal de verdad, para que el script sirva igual corrido
# a mano que desde otro script (o desde un agente, que no tiene TTY).
tty_flags=()
if [ -t 0 ] && [ -t 1 ]; then
    tty_flags=(-it)
fi

exec docker run "${tty_flags[@]}" --rm \
    --network=host \
    --ipc=host \
    --device /dev/dri \
    -e DISPLAY="${DISPLAY}" \
    -e QT_X11_NO_MITSHM=1 \
    -e LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-0}" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    -v "${REPO_ROOT}:/ws/AttaBot-Sim" \
    "${robot_mount[@]}" \
    "${IMAGE}" "$@"
