#!/bin/bash
set -eu
export PYTHONPATH="$PWD/external/ardupilot/modules/DroneCAN/pydronecan:$PWD/external/.sitl-python:${PYTHONPATH:-}" CCACHE_DISABLE=1 PYTHONDONTWRITEBYTECODE=1
cd external/bluerov_custommode
./waf configure --board navigator --out=build-nav --disable-tests --no-submodule-update
./waf sub -j3
