# ROS 2 Humble pe Jetson Nano (2019, JetPack 4.6.x / L4T r32.7).
#
# Fata de varianta anterioara, acest container NU mai are nevoie de acces la
# hardware: nu mai exista GPIO, nu mai exista I2C, nu mai e nevoie de
# Jetson.GPIO si nici de jetson-io. Tot ce atinge Jetson-ul sunt doua
# dispozitive USB-serial (ESP32 si, optional, lidarul).
#
# Nota: host-ul e Ubuntu 18.04 cu kernel 4.9, imaginea e Ubuntu 22.04. Vezi
# sectiunea de verificare din README inainte sa investesti timp.

FROM ros:humble-ros-base

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-tf2-ros-py \
    python3-colcon-common-extensions \
    python3-pip \
    build-essential cmake git \
    && rm -rf /var/lib/apt/lists/*

# casadi fixat: mpc_node foloseste sintaxa integrator() de la >= 3.6.
RUN python3 -m pip install --no-cache-dir --upgrade pip && \
    python3 -m pip install --no-cache-dir --default-timeout=1000 \
        "casadi>=3.6,<3.7" scipy numpy pyserial

WORKDIR /root/ros2_ws/src_external
RUN git clone --depth 1 https://github.com/Slamtec/sllidar_ros2.git

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV ROS_LOCALHOST_ONLY=1
ENV MAKEFLAGS="-j2"

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "[ -f /root/ros2_ws/install/setup.bash ] && source /root/ros2_ws/install/setup.bash" >> /root/.bashrc

WORKDIR /root/ros2_ws
CMD ["bash"]
