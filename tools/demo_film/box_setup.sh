#!/usr/bin/env bash
# ON THE RENTED VAST BOX ONLY (flag box_native_exec; user 2027-01-01: build the setup on the box, no 14 GB image push).
# Image ros:jazzy-ros-base (Ubuntu 24.04), run as root. Installs natively what gurdy2's docker/ros/Dockerfile (4c7d047)
# and our docker/px4/Dockerfile install (only the parts SkyFetch uses: no MuJoCo, RViz, langgraph, Nav2), builds PX4
# v1.17.0 SITL, Micro-XRCE-DDS-Agent v2.4.3 and px4_msgs release/1.17 at the same paths as the image (/opt/px4,
# /opt/px4_ws), installs the same /skyfetch_entrypoint.sh, and points /home/ubuntu/skyfetch + /root/skyfetch at the repo.
# The laptop's images are untouched. Versions found here go to $W/out/versions.txt (apt may be newer than the image).
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
W=/workspace; R=$W/skyfetch; mkdir -p $W/out
say() { echo "SKYFETCH $(date -u +%T) setup: $*"; }
apt_try() { for i in 1 2 3; do apt-get update -qq && apt-get install -y -qq --no-install-recommends "$@" >> $W/out/apt.log 2>&1 && return 0; sleep 10; done; tail -30 $W/out/apt.log; return 1; }
say "copy tool first (the laptop copies logs home with rsync from the first minute)"
apt_try rsync
nvidia_gl() {
  ldconfig -p | grep -q libEGL_nvidia.so.0 || return 1
  local J=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
  [ -f $J ] || { mkdir -p "$(dirname $J)"; echo '{"file_format_version":"1.0.0","ICD":{"library_path":"libEGL_nvidia.so.0"}}' > $J; }
  say "NVIDIA EGL present (host)"
}
nvidia_gl || { say "FAIL: the host gives no NVIDIA EGL (no GPU rendering): stop"; exit 3; }
say "ROS + Gazebo packages (gurdy2 docker/ros list, used parts)"
apt_try ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-slam-toolbox \
  ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-ros-gz-bridge liburdfdom-tools python3-colcon-common-extensions \
  python3-pip python3-pytest python3-yaml python3-numpy python3-scipy python3-matplotlib python3-pil python3-opencv \
  mesa-utils libgl1-mesa-dri libegl1 libglfw3 procps less
# GPU rendering: ONLY hosts that already provide NVIDIA EGL (user 2027-01-01). Box 69373737 gave only the compute
# libraries (ogre2 "OpenGL 3.3 is not supported", world hung at the first camera); on box 69376356 installing the
# GL/EGL libraries of the exact driver from NVIDIA's .run did not help (EGL still fell back to Mesa, cause not found).
bash $R/tools/demo_film/render_test.sh $W/out || { say "FAIL: Gazebo camera gave no frame in 180 s (render_test_topic.log, render_test_gz.log): stop"; exit 3; }
say "render test PASS: Gazebo camera frame on the GPU"
say "PX4 build tools (docker/px4 list) + film tools"
apt_try git ninja-build build-essential ccache cmake pkg-config python3-dev python3-venv libxml2-utils xsltproc \
  libeigen3-dev libopencv-dev zip unzip wget curl ca-certificates rsync ffmpeg gifsicle fonts-dejavu-core
J=$(nproc)
say "PX4 v1.17.0 source ($J CPUs)"
[ -d /opt/px4/.git ] || git clone --branch v1.17.0 --depth 1 --recurse-submodules --shallow-submodules -j 8 \
  https://github.com/PX4/PX4-Autopilot.git /opt/px4 > $W/out/px4_clone.log 2>&1
git -C /opt/px4 describe --tags --always > /opt/px4/PX4_VERSION.txt
echo "numpy==$(python3 -c 'import numpy; print(numpy.__version__)')" > /tmp/pip_constraints.txt
pip3 install -q --break-system-packages -c /tmp/pip_constraints.txt -r /opt/px4/Tools/setup/requirements.txt > $W/out/pip_px4.log 2>&1
pip3 install -q --break-system-packages -c /tmp/pip_constraints.txt onnxruntime==1.20.1 >> $W/out/pip_px4.log 2>&1
say "PX4 SITL build"
if [ ! -x /opt/px4/build/px4_sitl_default/bin/px4 ]; then
  ( set +u; source /opt/ros/jazzy/setup.bash
    export CMAKE_PREFIX_PATH=$(ls -d /opt/ros/jazzy/opt/*/ | tr '\n' ':')${CMAKE_PREFIX_PATH:-}
    cd /opt/px4 && make -j$J px4_sitl_default > /opt/px4/build_px4.log 2>&1 ) || { tail -60 /opt/px4/build_px4.log; exit 1; }
fi
test -x /opt/px4/build/px4_sitl_default/bin/px4
say "Micro-XRCE-DDS-Agent v2.4.3"
if ! command -v MicroXRCEAgent > /dev/null; then
  git clone --branch v2.4.3 --depth 1 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /opt/xrce > $W/out/xrce.log 2>&1
  cmake -S /opt/xrce -B /opt/xrce/build -DCMAKE_BUILD_TYPE=Release >> $W/out/xrce.log 2>&1
  cmake --build /opt/xrce/build -j$J >> $W/out/xrce.log 2>&1 && cmake --install /opt/xrce/build >> $W/out/xrce.log 2>&1 && ldconfig
fi
say "px4_msgs release/1.17"
if [ ! -f /opt/px4_ws/install/setup.bash ]; then
  git clone --branch release/1.17 --depth 1 https://github.com/PX4/px4_msgs.git /opt/px4_ws/src/px4_msgs > $W/out/px4_msgs.log 2>&1
  ( set +u; source /opt/ros/jazzy/setup.bash; cd /opt/px4_ws && MAKEFLAGS=-j$J colcon build --parallel-workers 4 \
      --cmake-args -DCMAKE_BUILD_TYPE=Release >> $W/out/px4_msgs.log 2>&1 ) || { tail -30 $W/out/px4_msgs.log; exit 1; }
fi
say "entrypoint + repo paths"
install -m 755 $R/docker/px4/entrypoint.sh /skyfetch_entrypoint.sh
mkdir -p /home/ubuntu; ln -sfn $R /home/ubuntu/skyfetch; ln -sfn $R /root/skyfetch
# NVIDIA's EGL for headless rendering: the driver comes from the host; the small vendor file is sometimes missing
JF=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
if ldconfig -p | grep -q libEGL_nvidia.so.0; then [ -f $JF ] || { mkdir -p "$(dirname $JF)"; echo '{"file_format_version":"1.0.0","ICD":{"library_path":"libEGL_nvidia.so.0"}}' > $JF; }
else say "WARNING: no NVIDIA EGL from the host: Gazebo would render on the CPU"; fi
say "our ROS workspace, hexapod packages included (run 1: s3_run.sh builds only skyfetch_uav + skyfetch_bringup, which
# need gurdy_description / gurdy_control already installed; on the laptop they were, from earlier hexapod runs)"
( set +u; source /opt/ros/jazzy/setup.bash; source /opt/px4_ws/install/setup.bash; cd $R/ros2_ws && \
  colcon build --packages-select gurdy_description gurdy_control gurdy_policy skyfetch_bringup skyfetch_uav \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF > $W/out/colcon_ws.log 2>&1 ) || { tail -30 $W/out/colcon_ws.log; exit 1; }
say "checksums of the uploaded weights"
( cd $R && sha256sum -c $W/up/weights.sha256 ) || { say "weights differ from the laptop's"; exit 2; }
{ cat /opt/px4/PX4_VERSION.txt; dpkg-query -W 'ros-jazzy-gz-*' 'ros-jazzy-ros-gz*' 'ros-jazzy-slam-toolbox' 'ros-jazzy-gz-ros2-control'
  python3 -c 'import numpy, onnxruntime; print("numpy", numpy.__version__, "onnxruntime", onnxruntime.__version__)'
  nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader; lscpu | grep 'Model name'; nproc; free -m | head -2
} > $W/out/versions.txt 2>&1
say "done"
