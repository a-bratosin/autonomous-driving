#!/bin/bash
set -e

IMAGE=jetson-ros-env

if command -v nvpmodel >/dev/null 2>&1; then
    echo ">> Modul 10 W (toate cele 4 core-uri) + ceasuri fixate..."
    sudo nvpmodel -m 0
    sudo jetson_clocks
fi

echo ">> Construiesc ${IMAGE}..."
docker build --network=host -t "${IMAGE}" -f Dockerfile.jetson .

DEVICE_ARGS=()
for dev in /dev/esp32 /dev/rplidar; do
    if [ -e "$dev" ]; then
        DEVICE_ARGS+=(--device "$dev")
    else
        echo "!! $dev lipseste - vezi udev/99-robot.rules"
    fi
done

# Fara --privileged, fara mount-uri de /sys: nu mai atingem GPIO sau I2C.
docker run -it --rm \
    --net=host --ipc=host \
    --security-opt seccomp=unconfined \
    "${DEVICE_ARGS[@]}" \
    -v "$(pwd)/ros2_ws:/root/ros2_ws" \
    "${IMAGE}"
