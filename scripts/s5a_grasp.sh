#!/usr/bin/env bash
# S5a grasp dev runs (user-approved plan 2026-12-21): hexapod + arm ONLY, skyfetch_lab at the 1 ms step (the arm runs
# only at 1 ms, design.md §12.15), each dev object alone (tests/dev/s5a_dev_v1.yaml), scripts/s5a_grasp.py.
# ONE container, under the shared lock. Output: results/s5a/grasp_<ts>/
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE=skyfetch/px4:jazzy-v1.17.0
NAME=skyfetch_s5a_$$
REPO=$(pwd)
N=${N:-5}
MODES=${MODES:-A,B}
SERVO=${SERVO:-}                       # SERVO=servo: S5b wrist-camera visual servo before the grasp (flag ugv_visual_servo)
DEV=${DEV:-tests/dev/s5a_dev_v1.yaml}     # S7 readiness: DEV=tests/dev/s5c_small_box_v1.yaml
WALK=false; [ "$SERVO" = walk ] && WALK=true   # S5c carry-walk probe: SERVO=walk (hexapod IMU + gurdy2 policy node)
PROBE_STEPS=${PROBE_STEPS:-}             # S5c carry-slip probe: SERVO=probe PROBE_STEPS=0.02,0.01,0.005 (can, mode A)
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s5a_grasp" || exit 1
out=results/s5a/grasp${SERVO:+_$SERVO}_$(basename "$DEV" .yaml)_$(date +%Y%m%dT%H%M%S); mkdir -p "$out"
echo "modes=$MODES servo=${SERVO:-off} n=$N dev=$DEV probe=$PROBE_STEPS wrist_yaw=${UGV_WRIST_YAW:-false}" > "$out/config.txt"
cin=/home/ubuntu/skyfetch/$out
cleanup() {
  kill "${sampler:-}" "${psamp:-}" "${hostmon:-}" 2>/dev/null || true
  docker logs "$NAME" > "$out/container.log" 2>&1 || true
  docker stop -t 5 "$NAME" > /dev/null 2>&1 || true            # only the container this script started
  docker rm "$NAME" > /dev/null 2>&1 || true
}
trap cleanup EXIT
docker run -d --name "$NAME" --init --memory 6g --network none \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib \
  -e ROS_DOMAIN_ID=10 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=skyfetch_s5a \
  -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/home/ubuntu/skyfetch/sim/models/objects:/opt/px4/Tools/simulation/gz/models \
  -v "$REPO":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
scripts/host_monitor.sh "$out/host.tsv" 5 & hostmon=$!   # host log (user 2026-12-21: d2 freeze)
( while true; do docker exec "$NAME" ps -eo rss=,comm= 2>/dev/null | sort -rn | head -8 | \
    awk -v t="$(date +%s)" '{printf "%s\t%s\t%s\n", t, $2, $1}' >> "$out/procs.tsv"; sleep 5; done ) & psamp=$!
dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dx "bash /home/ubuntu/skyfetch/scripts/s2_spawn_hexapod.sh $cin build" || { echo "workspace build failed"; exit 4; }
t0=$(date +%s)
dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && gz sim -s -r --headless-rendering \
     /home/ubuntu/skyfetch/sim/worlds/skyfetch_lab_1ms.sdf > $cin/gz.log 2>&1"
for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/skyfetch_lab/clock" && break; sleep 1; done
echo "gz up after $(( $(date +%s) - t0 )) s"
dxd "ros2 run ros_gz_bridge parameter_bridge /world/skyfetch_lab/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
     /wrist_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image /wrist_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
     /wrist_camera/trigger@std_msgs/msg/Bool]gz.msgs.Boolean \
     /world/skyfetch_lab/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V \
     --ros-args -r /world/skyfetch_lab/clock:=/clock > $cin/bridge.log 2>&1"
dxd "cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash && export PYTHONPATH=/home/ubuntu/skyfetch/third_party/gurdy_core:\$PYTHONPATH && \
     ros2 launch skyfetch_bringup spawn_hexapod.launch.py world:=skyfetch_lab x:=1.0 y:=3.0 sensors:=$WALK > $cin/hexapod.log 2>&1"
for i in $(seq 120); do dx "ros2 control list_controllers 2>/dev/null | grep -q 'arm_controller.*active'" && break; sleep 1; done
dx "ros2 control list_controllers" > "$out/controllers.txt" 2>&1 || true
grep -q "arm_controller.*active" "$out/controllers.txt" || { echo "arm controller not active"; tail -20 "$out/hexapod.log"; exit 5; }
sleep 8
if [ $WALK = true ]; then                # as S2c (scripts/s2_smoke.sh walk): IMU bridge + policy node
  dxd "ros2 run ros_gz_bridge parameter_bridge /imu@sensor_msgs/msg/Imu[gz.msgs.IMU /model/gurdy/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry --ros-args -r /model/gurdy/odometry:=/odom/ground_truth > $cin/bridge_imu.log 2>&1"
  dxd "cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash && export PYTHONPATH=/home/ubuntu/skyfetch/third_party/gurdy_core:\$PYTHONPATH \
       && ros2 run gurdy_policy policy_node --ros-args -p model:=/home/ubuntu/skyfetch/models/policy/terrain_dr2_15M.onnx \
       > $cin/policy.log 2>&1"
  for i in $(seq 60); do grep -q "policy node: mode=" "$out/policy.log" 2>/dev/null && break; sleep 1; done
  grep -q "policy node: mode=" "$out/policy.log" || { echo "policy node did not start"; tail -20 "$out/policy.log"; exit 4; }
  head -2 "$out/policy.log"; sleep 5
fi
echo "spawn fold: $(grep -o 'Goal finished with status: [A-Z]*' "$out/hexapod.log" | tail -1)"
set +e
dx "cd /home/ubuntu/skyfetch && source ros2_ws/install/setup.bash && DEV=/home/ubuntu/skyfetch/$DEV PROBE_STEPS=$PROBE_STEPS UGV_WRIST_YAW=${UGV_WRIST_YAW:-false} WALK_DIST=${WALK_DIST:-1.0} WALK_DIR=${WALK_DIR:-} WALK_KCT=${WALK_KCT:-0} WALK_FINE=${WALK_FINE:-0} WALK_SMOOTH=${WALK_SMOOTH:-0} WALK_SPEED=${WALK_SPEED:-0.08} KEEP_Z=${KEEP_Z:-1} timeout 7000 python3 scripts/s5a_grasp.py $cin $N $MODES $SERVO" \
  > "$out/run.log" 2>&1
rc=$?
set -e
grep '^{' "$out/run.log" | cut -c1-300 || true
grep 'SUMMARY' "$out/run.log" | tail -1 || true
{
  echo "rc=$rc wall_s=$(( $(date +%s) - t0 ))"
  scripts/host_summary.sh "$out/host.tsv"   # host_summary
  echo "wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv")"
  echo "wsl_avail_min_mb=$(awk 'NR>1{if(m==""||$3<m)m=$3}END{print m}' "$out/ram.tsv")"
  echo "container_peak_mib=$(awk 'NR>1 && $4!="-"{gsub("MiB","",$4); if($4+0>m)m=$4+0}END{print m}' "$out/ram.tsv")"
} | tee "$out/summary.txt"
exit $rc
