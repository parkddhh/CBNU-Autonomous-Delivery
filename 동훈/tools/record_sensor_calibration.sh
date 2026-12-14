#!/usr/bin/env bash
# Capture on the simulator host; does not move the vehicle.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
exec /usr/bin/python3 /home/a/morai_ws/tools/capture_sensor_calibration.py "$@"
