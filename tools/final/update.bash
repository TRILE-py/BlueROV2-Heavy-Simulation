#!/usr/bin/env bash
set -eu
export MPLCONFIGDIR=$(mktemp -d)
PYTHONPATH=external/.sitl-python python3 tools/final/archive.py
for step in evaluate distance figures metrics source_images;do python3 "tools/final/$step.py";done
python3 tools/final/bridge.py
