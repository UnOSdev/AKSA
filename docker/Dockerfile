# AKSA: autonomous fixed-wing search-and-rescue simulation (PX4 SITL + Gazebo Harmonic + ROS 2 Humble).
#
# Build from the repository root (the folder that holds ros2_ws/ and docker/):
#   docker build -f docker/Dockerfile -t aksa .
# Run with docker/run.sh (GPU, X11, host network). First build: about 1 hour and ~15 GB of disk.
#
# Pinned versions are the ones every result in test_results/ was measured with.
FROM osrf/ros:humble-desktop-full

ARG PX4_COMMIT=0a441d94438aa6ba191efffe3f2e90c6ff2f80fe
ARG PX4_GZ_COMMIT=bb0b9cf974acf4f1bcb5f5fcf80b88841562dea9
ARG PX4_MSGS_COMMIT=6bcc947769de6fe545434be3ae6c18bb0aebe72a
ARG XRCE_AGENT_VERSION=v3.0.1
# Parallel compile jobs: the PX4 build runs out of memory on an 8 GB machine with the default.
ARG JOBS=4

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]
WORKDIR /root/workspace

# PX4's setup script calls sudo; we are root here.
RUN apt-get update && apt-get install -y --no-install-recommends sudo git wget lsb-release \
        python3-pip python3-pyqt5 \
    && rm -rf /var/lib/apt/lists/*

# PX4 at the measured commit, with its Gazebo models submodule at the measured commit.
RUN git clone https://github.com/PX4/PX4-Autopilot.git \
    && cd PX4-Autopilot && git checkout ${PX4_COMMIT} \
    && git submodule update --init --recursive \
    && git -C Tools/simulation/gz checkout ${PX4_GZ_COMMIT}

# Every pip call below (PX4's script included) must keep NumPy below 2: Ubuntu 22.04's cv2, cv_bridge and
# SciPy are built against NumPy 1.x.
COPY ros2_ws/src/aksa_bringup/requirements.txt /tmp/aksa_requirements.txt
ENV PIP_CONSTRAINT=/tmp/aksa_requirements.txt

# PX4 toolchain, Python packages and Gazebo Harmonic (PX4's own script; no NuttX = no flight-controller toolchain).
RUN bash PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx && rm -rf /var/lib/apt/lists/*

# Python packages of our nodes; fail here (minutes in) rather than after the long builds if NumPy is wrong.
RUN python3 -m pip install --no-cache-dir -r /tmp/aksa_requirements.txt \
    && source /opt/ros/humble/setup.bash \
    && python3 -c "import numpy, cv2, cv_bridge, scipy.ndimage, onnxruntime, pymavlink, pyulog, gz.transport13; \
assert numpy.__version__.startswith('1.'), numpy.__version__; print('python ok, numpy', numpy.__version__)"

# Micro XRCE-DDS Agent (PX4 <-> ROS 2 bridge).
RUN git clone -b ${XRCE_AGENT_VERSION} https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /opt/Micro-XRCE-DDS-Agent \
    && cd /opt/Micro-XRCE-DDS-Agent && mkdir build && cd build \
    && cmake .. && make -j${JOBS} && make install && ldconfig

# Our three local PX4 changes (see ros2_ws/src/aksa_bringup/patches/README.md), then build PX4 SITL.
COPY ros2_ws/src/aksa_bringup/patches /tmp/aksa_patches
RUN git -C PX4-Autopilot apply /tmp/aksa_patches/px4-offboard-course-nan.patch \
    && git -C PX4-Autopilot apply /tmp/aksa_patches/px4-tecs-datum-step.patch \
    && git -C PX4-Autopilot/Tools/simulation/gz apply /tmp/aksa_patches/px4-gz-rc-cessna-cameras.patch \
    && cd PX4-Autopilot && make px4_sitl_default -j${JOBS}

# ROS 2 workspace: px4_msgs (must match the PX4 commit: topic names are versioned) and the AKSA packages.
RUN mkdir -p ros2_ws/src && git clone https://github.com/PX4/px4_msgs.git ros2_ws/src/px4_msgs \
    && git -C ros2_ws/src/px4_msgs checkout ${PX4_MSGS_COMMIT}
RUN source /opt/ros/humble/setup.bash && cd ros2_ws \
    && colcon build --packages-select px4_msgs --parallel-workers 1
COPY ros2_ws/src/aksa_interfaces ros2_ws/src/aksa_interfaces
COPY ros2_ws/src/aksa_bringup ros2_ws/src/aksa_bringup
COPY ros2_ws/src/aksa_core ros2_ws/src/aksa_core
COPY ros2_ws/src/aksa_perception ros2_ws/src/aksa_perception
COPY ros2_ws/src/aksa_ground_station ros2_ws/src/aksa_ground_station
# Generates the worlds' meshes (about 1 minute).
RUN source /opt/ros/humble/setup.bash && cd ros2_ws \
    && colcon build --packages-skip px4_msgs --parallel-workers 2

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh && echo "source /root/workspace/ros2_ws/install/setup.bash" >> /root/.bashrc
ENV QT_X11_NO_MITSHM=1
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
