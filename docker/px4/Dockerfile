# SkyFetch S2: PX4 v1.17.0 SITL + Micro-XRCE-DDS-Agent + px4_msgs on top of the EXISTING gurdy2/ros:jazzy image.
# Derived image only: the base is never rebuilt (CLAUDE.md rule 8). Gazebo = the base's ROS vendor gz-sim 8 (Harmonic);
# nothing from the OSRF apt repo, so PX4 cannot pick up a second Gazebo.
FROM gurdy2/ros:jazzy

USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG DEBIAN_FRONTEND=noninteractive
ARG PX4_TAG=v1.17.0
ARG XRCE_TAG=v2.4.3
ARG PX4_MSGS_BRANCH=release/1.17
ARG JOBS=4

RUN apt-get update && apt-get install -y --no-install-recommends \
      git ninja-build build-essential ccache cmake pkg-config python3-dev python3-venv \
      libxml2-utils xsltproc libeigen3-dev libopencv-dev zip unzip wget curl ca-certificates rsync \
      ros-jazzy-ros-gz-bridge \
    && rm -rf /var/lib/apt/lists/*

# PX4 source at the pinned tag (shallow, submodules shallow)
RUN git clone --branch ${PX4_TAG} --depth 1 --recurse-submodules --shallow-submodules -j 4 \
      https://github.com/PX4/PX4-Autopilot.git /opt/px4 \
 && git -C /opt/px4 describe --tags --always > /opt/px4/PX4_VERSION.txt

# PX4 python build requirements. numpy is PINNED to the base image's Debian numpy (ROS depends on it; pip cannot
# uninstall a Debian package: INC-2026-12-18-02)
RUN echo "numpy==$(python3 -c 'import numpy; print(numpy.__version__)')" > /tmp/pip_constraints.txt \
 && pip3 install --no-cache-dir --break-system-packages -c /tmp/pip_constraints.txt \
      -r /opt/px4/Tools/setup/requirements.txt \
 && python3 -c "import numpy; print('numpy', numpy.__version__)"

# Build SITL against the vendor Gazebo libraries
RUN source /opt/ros/jazzy/setup.bash \
 && export CMAKE_PREFIX_PATH=$(ls -d /opt/ros/jazzy/opt/*/ | tr '\n' ':')${CMAKE_PREFIX_PATH} \
 && cd /opt/px4 \
 && { make -j${JOBS} px4_sitl_default > /opt/px4/build_px4.log 2>&1 || { tail -n 120 /opt/px4/build_px4.log; exit 1; }; } \
 && tail -n 15 /opt/px4/build_px4.log \
 && grep -iE "gz|gazebo" /opt/px4/build_px4.log | grep -iE "found|not found|skip" | head -n 20 ; \
    test -x /opt/px4/build/px4_sitl_default/bin/px4

# Micro-XRCE-DDS-Agent (superbuild pulls its own Fast-DDS)
RUN git clone --branch ${XRCE_TAG} --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /opt/xrce \
 && cmake -S /opt/xrce -B /opt/xrce/build -DCMAKE_BUILD_TYPE=Release \
 && cmake --build /opt/xrce/build -j${JOBS} && cmake --install /opt/xrce/build && ldconfig \
 && rm -rf /opt/xrce/build

# px4_msgs matching the firmware
RUN git clone --branch ${PX4_MSGS_BRANCH} --depth 1 https://github.com/PX4/px4_msgs.git /opt/px4_ws/src/px4_msgs \
 && source /opt/ros/jazzy/setup.bash && cd /opt/px4_ws \
 && MAKEFLAGS=-j${JOBS} colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf /opt/px4_ws/build /opt/px4_ws/log

RUN chown -R ubuntu:ubuntu /opt/px4 /opt/px4_ws
COPY entrypoint.sh /skyfetch_entrypoint.sh
RUN chmod +x /skyfetch_entrypoint.sh

# S2c: onnxruntime for the hexapod walking policy (gurdy3's pin); numpy kept at the base version (INC-2026-12-18-02)
RUN echo "numpy==$(python3 -c 'import numpy; print(numpy.__version__)')" > /tmp/pip_constraints.txt \
 && pip3 install --no-cache-dir --break-system-packages -c /tmp/pip_constraints.txt onnxruntime==1.20.1 \
 && python3 -c "import onnxruntime, numpy; print('onnxruntime', onnxruntime.__version__, 'numpy', numpy.__version__)"

USER ubuntu
WORKDIR /home/ubuntu/skyfetch
ENTRYPOINT ["/skyfetch_entrypoint.sh"]
CMD ["bash"]
