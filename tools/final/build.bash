#!/bin/bash
set -eu
root=$(pwd)
cd external/"$1"
export PYTHONPATH="$root/external/ardupilot/modules/DroneCAN/pydronecan:$root/external/.sitl-python:${PYTHONPATH:-}" CC=/usr/bin/gcc CXX=/usr/bin/g++ CCACHE_DISABLE=1 PYTHONDONTWRITEBYTECODE=1
if ! grep -q 'ROV2 freshwater' libraries/AP_Baro/AP_Baro_SITL.cpp; then
 grep -q 'float p = SSL_AIR_PRESSURE \* delta;' libraries/AP_Baro/AP_Baro_SITL.cpp
 sed -i 's/float p = SSL_AIR_PRESSURE \* delta;/float p = SSL_AIR_PRESSURE - 9810.0f * sim_alt; \/\/ ROV2 freshwater, z up [m], pressure [Pa]/' libraries/AP_Baro/AP_Baro_SITL.cpp
fi
./waf configure --board sitl --disable-tests --no-submodule-update
./waf sub -j5
