#!/bin/sh
# 펌웨어 시뮬레이터 빌드:  sh e2e/fw_sim/build.sh [펌웨어.ino]   → e2e/fw_sim/fw_sim
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
INO=${1:-$ROOT/Control/ElevatorCar/new_elev_refactored/original/new_elev__1.ino}
INO=$(cd "$(dirname "$INO")" && pwd)/$(basename "$INO")
if [ ! -d "$HERE/.deps/ArduinoJson" ]; then
    git clone -q --depth 1 https://github.com/bblanchon/ArduinoJson.git "$HERE/.deps/ArduinoJson"
fi
g++ -std=c++17 -O1 -w -I"$HERE" -I"$HERE/.deps/ArduinoJson/src" -DFIRMWARE="\"$INO\"" \
    -include Arduino.h "$HERE/sim_main.cpp" -o "$HERE/fw_sim" -lpthread
echo "빌드: $HERE/fw_sim  (펌웨어 $INO)"
