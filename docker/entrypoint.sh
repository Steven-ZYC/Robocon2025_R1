#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash

if [ -f /opt/robocon_ws/install/setup.bash ]; then
  source /opt/robocon_ws/install/setup.bash
fi

exec "$@"
