#!/bin/bash
# Porneste puntea ESP32 + MPC-ul in containerul ROS 2 si se opreste singur la final.
#   ./ruleaza_mpc.sh NUME TRASEU 'ARGUMENTE' [V_CMS]
#   ./ruleaza_mpc.sh elipsa1 elipsa '[60.0, 35.0, 1.0, 0.0]' 30
#   ./ruleaza_mpc.sh linie1 linie '[80.0, 0.0, 0.0]' 30
#   ./ruleaza_mpc.sh tine1 tine '[0.0]'
# Logurile: ros2_ws/loguri/NUME_tele.csv (telemetria, ca la stream_test.py) si NUME_mpc.csv.
set -e
NAME=${1:?nume}; TRAJ=${2:?traseu}; ARGS=${3:?argumente}; V=${4:-30.0}
PORT=${PORT:-/dev/ttyUSB0}
cd "$(dirname "$0")"
mkdir -p ros2_ws/loguri
TTY=(); [ -t 0 ] && TTY=(-it)
exec docker run --rm "${TTY[@]}" --net=host --ipc=host --device "$PORT" \
    -v "$(pwd)/ros2_ws:/root/ros2_ws" jetson-ros-env bash -c "
source /opt/ros/humble/setup.bash && source /root/ros2_ws/install/setup.bash &&
ros2 launch robot_bringup robot.launch.py port:=$PORT run:=$NAME traj:=$TRAJ traj_args:='$ARGS' v:=$V"
