#!/bin/bash
# Start the AKSA image with the same settings as the development container:
# NVIDIA GPU, the host's X11 display, host network and IPC (ROS 2 and the Gazebo transport use both).
# usage: docker/run.sh [command...]       e.g. docker/run.sh ros2 launch aksa_bringup simulation.launch.py
# Needs: Docker with the NVIDIA Container Toolkit. Without an NVIDIA GPU, remove --gpus and the two NVIDIA
# variables (Gazebo then renders on the CPU and runs much slower).
IMAGE=${AKSA_IMAGE:-aksa}
xhost +local:root > /dev/null 2>&1 || echo "note: xhost not found; windows may not open"
exec docker run -it --rm \
    --gpus all \
    --network host --ipc host \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e QT_X11_NO_MITSHM=1 \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    --name aksa \
    "$IMAGE" "$@"
