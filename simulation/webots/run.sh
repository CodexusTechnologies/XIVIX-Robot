#!/bin/sh
# Build the controller and run every size without a window. Needs WEBOTS_HOME (R2025a).
set -e
cd "$(dirname "$0")"
: "${WEBOTS_HOME:?set WEBOTS_HOME to the Webots folder}"
CORE=../../firmware/core/src
gcc -O2 -std=gnu11 -Wall -I$CORE -I"$WEBOTS_HOME/include/controller/c" -o controllers/xivix_controller/xivix_controller controllers/xivix_controller/xivix_controller.c $CORE/*.c $CORE/generated/*.c -L"$WEBOTS_HOME/lib/controller" -lController -Wl,-rpath,"$WEBOTS_HOME/lib/controller" -lm
OUT=$PWD/results.txt; : > "$OUT"
for s in ${*:-mini junior human}; do
  XIVIX_AUTOQUIT=$OUT timeout 900 xvfb-run -a "$WEBOTS_HOME/webots" --batch --mode=fast --no-rendering --minimize --stdout --stderr worlds/xivix_$s.wbt || true
done
cat "$OUT"
