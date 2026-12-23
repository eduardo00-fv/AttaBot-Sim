#!/bin/bash
# Compila el firmware del Atta-Bot para correrlo dentro de Webots.
# Uso: firmware_real/compilar.sh   (ATTABOT_REPO=/ruta/Atta-Bot si no esta al lado)
#
# Estatico, porque Webots corre en flatpak con otra glibc.
set -eu
AQUI=$(cd "$(dirname "$0")" && pwd)
REPO=${ATTABOT_REPO:-$AQUI/../../Atta-Bot-P_ed}
C=$REPO/Controller
if [ ! -f "$C/tests/robot_falso.h" ]; then
	echo "No encuentro $C/tests/robot_falso.h: hace falta la rama etapa3-movimiento o posterior" >&2
	exit 1
fi
OUT=${ATTABOT_OUT:-$AQUI/build}   # otra carpeta, para comparar dos versiones
mkdir -p "$OUT"
g++ -std=c++17 -O2 -static -w -I"$C/tests/stubs/firmware" -I"$C/tests/stubs" \
	-I"$C" -I"$C/tests" "$AQUI/robot_webots.cpp" -o "$OUT/robot_webots"
git -C "$REPO" describe --always --dirty 2>/dev/null > "$OUT/version.txt" || echo "copia sin git" > "$OUT/version.txt"
echo "listo: firmware $(cat "$OUT/version.txt")"
