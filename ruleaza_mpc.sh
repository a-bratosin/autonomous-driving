#!/bin/bash
# Porneste puntea ESP32 + MPC-ul in containerul ROS 2 si se opreste singur la final.
#   ./ruleaza_mpc.sh NUME TRASEU 'ARGUMENTE' [V_CMS]
#   ./ruleaza_mpc.sh elipsa1 elipsa '[60.0, 35.0, 1.0, 0.0]' 30
#   ./ruleaza_mpc.sh linie1 linie '[80.0, 0.0, 0.0]' 30
#   ./ruleaza_mpc.sh tine1 tine '[0.0]'
#   LIDAR=1 ./ruleaza_mpc.sh ... -> v2: lidarul, obstacolele in MPC si oprirea de siguranta
#   VMAX=0.25 ./ruleaza_mpc.sh ... -> limita de viteza TOTALA a MPC-ului (m/s; implicit 0.6)
#   RPM=170 ./ruleaza_mpc.sh ...   -> limita rotilor in plan (implicit 190; mai mic = mai mult
#                                     loc pentru corectia ESP32 in manevre bruste)
# Logurile: ros2_ws/loguri/NUME_tele.csv (telemetria, ca la stream_test.py), NUME_mpc.csv
# si, cu LIDAR=1, NUME_obs.csv. Toata iesirea (si mesajele ESP32) in NUME_launch.log.
set -e
NAME=${1:?nume}; TRAJ=${2:?traseu}; ARGS=${3:?argumente}; V=${4:-30.0}
PORT=${PORT:-/dev/esp32}
cd "$(dirname "$0")"
mkdir -p ros2_ws/loguri
TTY=(); [ -t 0 ] && TTY=(-it)
LIDAR_DEV=(); LIDAR_ARG=""
if [ "${LIDAR:-0}" = "1" ]; then
    LIDAR_PORT=${LIDAR_PORT:-/dev/rplidar}
    LIDAR_DEV=(--device "$LIDAR_PORT"); LIDAR_ARG="use_lidar:=true lidar_port:=$LIDAR_PORT"
fi
# exec: semnalul de oprire (Ctrl+C, timeout) ajunge direct la container; iesirea se
# copiaza in NUME_launch.log prin tee, intr-un proces separat
exec > >(tee "ros2_ws/loguri/${NAME}_launch.log") 2>&1
exec docker run --rm "${TTY[@]}" --net=host --ipc=host \
    --security-opt seccomp=unconfined \
    --device "$PORT" "${LIDAR_DEV[@]}" \
    -v "$(pwd)/ros2_ws:/root/ros2_ws" jetson-ros-env bash -c "
set -e
source /opt/ros/humble/setup.bash
if [ -f /opt/sllidar_ws/install/setup.bash ]; then
    source /opt/sllidar_ws/install/setup.bash
fi
if [ ! -f /root/ros2_ws/install/setup.bash ]; then
    echo '>> ros2_ws nu e compilat; rulez colcon build...'
    cd /root/ros2_ws && colcon build --symlink-install
fi
source /root/ros2_ws/install/setup.bash
exec ros2 launch robot_bringup robot.launch.py port:=$PORT run:=$NAME traj:=$TRAJ traj_args:='$ARGS' v:=$V v_max:=${VMAX:-0.6} rpm_max:=${RPM:-190.0} $LIDAR_ARG"
