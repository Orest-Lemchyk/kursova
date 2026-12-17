#!/usr/bin/env bash
cd "$(dirname "$0")/../src/uav_mission" || exit 1
python3 -m coverage run --source=uav_mission --omit="*_node.py,*mapper.py,*ardupilot.py" -m pytest -q -p no:cacheprovider test
python3 -m coverage report -m
