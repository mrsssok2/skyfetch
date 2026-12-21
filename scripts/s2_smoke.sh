#!/usr/bin/env bash
# S2 smoke: headless gz + PX4 SITL x500 (standalone) + uXRCE agent + our first-flight node, in ONE container, under the
# shared lock for the whole run. Measures RAM (WSL, container, per process) and RTF.
#   scripts/s2_smoke.sh [CONFIG]     CONFIG = drone (default) | drone_hexapod | drone_hexapod_cam | walk
#   walk (S2c) = drone_hexapod_cam + hexapod IMU + walking policy; the hexapod walks 0.10 m/s for 30 s while the drone hovers
# Output: results/s2/smoke_<config>_<ts>/
set -euo pipefail
cd "$(dirname "$0")/.."
CONFIG=${1:-drone}
IMAGE=skyfetch/px4:jazzy-v1.17.0
NAME=skyfetch_s2_$$
REPO=$(pwd)
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && [ "${SKYFETCH_LOCK_HELD:-0}" = 1 ] || gpu_lock_acquire "skyfetch:s2_smoke_$CONFIG" || exit 1
out=results/s2/smoke_${CONFIG}_$(date +%Y%m%dT%H%M%S); mkdir -p "$out"
cin=/home/ubuntu/skyfetch/$out                                    # same folder inside the container
# drone_hexapod_cam: our x500_skyfetch_cam (320x240 RGB-D, 5 Hz) spawned by us; PX4 attaches to it (PX4_GZ_MODEL_NAME)
# and the container gets the WSL GPU (d3d12, as gurdy2 measured) for camera rendering.
MODEL=gz_x500; GZ_MODEL=x500_0; GPU_ARGS=()
if [ "$CONFIG" = drone_hexapod_cam ] || [ "$CONFIG" = walk ]; then
  GZ_MODEL=x500_cam_0
  GPU_ARGS=(--device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
            -e LD_LIBRARY_PATH=/usr/lib/wsl/lib)
fi

cleanup() {
  kill "${sampler:-}" "${psamp:-}" "${hostmon:-}" 2>/dev/null || true
  docker logs "$NAME" > "$out/container.log" 2>&1 || true
  docker stop -t 5 "$NAME" > /dev/null 2>&1 || true            # only the container this script started
  docker rm "$NAME" > /dev/null 2>&1 || true
}
trap cleanup EXIT

docker run -d --name "$NAME" --init --memory 6g --network none "${GPU_ARGS[@]}" \
  -e ROS_DOMAIN_ID=7 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=skyfetch_s2 \
  -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/opt/px4/Tools/simulation/gz/models:/opt/px4/Tools/simulation/gz/worlds \
  -v "$REPO":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
echo "container $NAME started"
scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
scripts/host_monitor.sh "$out/host.tsv" 5 & hostmon=$!   # host log (user 2026-12-21: d2 freeze)
( while true; do docker exec "$NAME" ps -eo rss=,comm= 2>/dev/null | sort -rn | head -8 | \
    awk -v t="$(date +%s)" '{printf "%s\t%s\t%s\n", t, $2, $1}' >> "$out/procs.tsv"; sleep 5; done ) & psamp=$!

dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }

if [ "$CONFIG" != drone ]; then
  dx "bash /home/ubuntu/skyfetch/scripts/s2_spawn_hexapod.sh $cin build" || { echo "workspace build failed"; exit 4; }
fi
t0=$(date +%s)
WORLD_SDF=/opt/px4/Tools/simulation/gz/worlds/default.sdf
[ "$CONFIG" = walk ] && WORLD_SDF=/home/ubuntu/skyfetch/sim/worlds/default_1ms.sdf    # 1 ms physics for the hexapod (S2c)
[ -n "${S2_WORLD_SDF:-}" ] && WORLD_SDF=$S2_WORLD_SDF
echo "world: $WORLD_SDF" | tee "$out/world.txt"
dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && gz sim -s -r --headless-rendering $WORLD_SDF > $cin/gz.log 2>&1"
for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/default/clock" && break; sleep 1; done
echo "gz up after $(( $(date +%s) - t0 )) s"
dxd "ros2 run ros_gz_bridge parameter_bridge /world/default/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
     --ros-args -r /world/default/clock:=/clock > $cin/bridge.log 2>&1"

if [ "$CONFIG" != drone ]; then
  SENS=false; [ "$CONFIG" = walk ] && SENS=true
  dx "SENSORS=$SENS bash /home/ubuntu/skyfetch/scripts/s2_spawn_hexapod.sh $cin" || { echo "hexapod spawn failed"; exit 4; }
fi
if [ "$CONFIG" = walk ]; then
  dxd "ros2 run ros_gz_bridge parameter_bridge /imu@sensor_msgs/msg/Imu[gz.msgs.IMU \
       /model/gurdy/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry --ros-args -r /model/gurdy/odometry:=/odom/ground_truth \
       > $cin/bridge_ugv.log 2>&1"
  dxd "cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash && export PYTHONPATH=/home/ubuntu/skyfetch/third_party/gurdy_core:\$PYTHONPATH \
       && ros2 run gurdy_policy policy_node --ros-args -p model:=/home/ubuntu/skyfetch/models/policy/terrain_dr2_15M.onnx \
       > $cin/policy.log 2>&1"
  for i in $(seq 60); do grep -q "policy node: mode=" "$out/policy.log" 2>/dev/null && break; sleep 1; done
  grep -q "policy node: mode=" "$out/policy.log" || { echo "policy node did not start"; tail -20 "$out/policy.log"; exit 4; }
  head -3 "$out/policy.log"
fi

ATTACH=""
if [ "$GZ_MODEL" != x500_0 ]; then
  dx "gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
      --req 'sdf_filename: \"/home/ubuntu/skyfetch/sim/models/x500_skyfetch_cam/model.sdf\" name: \"$GZ_MODEL\" \
      pose: {position: {x: 1, y: 1, z: 0.25}}'" > "$out/spawn_uav.txt" 2>&1 || { echo "uav spawn failed"; exit 4; }
  ATTACH="PX4_GZ_MODEL_NAME=$GZ_MODEL"
fi
dxd "mkdir -p /opt/px4/build/px4_sitl_default/rootfs && cd /opt/px4/build/px4_sitl_default/rootfs && PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=default PX4_SIM_MODEL=$MODEL $ATTACH \
     PX4_GZ_MODEL_POSE='1,1,0.25,0,0,0' PX4_UXRCE_DDS_NS=uav HEADLESS=1 ../bin/px4 -d > $cin/px4.log 2>&1"
dxd "MicroXRCEAgent udp4 -p 8888 > $cin/agent.log 2>&1"
for i in $(seq 120); do grep -q 'Startup script returned successfully' "$out/px4.log" 2>/dev/null && break; sleep 1; done
grep -q 'Startup script returned successfully' "$out/px4.log" || { echo "PX4 not started"; exit 5; }
[ "$(stat -c %s "$out/px4.log")" -lt 5000000 ] || { echo "px4.log too big (interactive shell?)"; exit 5; }
echo "PX4 started after $(( $(date +%s) - t0 )) s"
dx "cd /opt/px4/build/px4_sitl_default && python3 /home/ubuntu/skyfetch/scripts/s2_px4_params.py /home/ubuntu/skyfetch/config/px4_params.yaml" \
  > "$out/params.log" 2>&1 || { echo "param apply failed (see params.log)"; exit 6; }
for i in $(seq 60); do dx "ros2 topic list 2>/dev/null | grep -q /uav/fmu/out/vehicle_status" && break; sleep 1; done
for i in $(seq 60); do grep -q 'Ready for takeoff' "$out/px4.log" && break; sleep 1; done
grep -q 'Ready for takeoff' "$out/px4.log" && echo "PX4 ready for takeoff after $(( $(date +%s) - t0 )) s" \
  || echo "WARN: no 'Ready for takeoff' in px4.log after the params (the flight will show why)"
dx "ros2 topic list" > "$out/ros_topics.txt" 2>&1 || true

if [ "$GZ_MODEL" != x500_0 ]; then         # a camera renders only with a subscriber: count frames over 40 s wall
  dxd "timeout 40 gz topic -e -t /uav/camera/image | grep -c '^header' > $cin/cam_frames_40s.txt"
  dxd "timeout 40 gz topic -e -t /uav/camera/depth_image | grep -c '^header' > $cin/depth_frames_40s.txt"
  ( for i in $(seq 60); do nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader,nounits \
      | awk -v t="$(date +%s)" '{print t", "$0}' >> "$out/gpu.csv"; sleep 2; done ) &
fi
HOVER=10; [ "$CONFIG" = walk ] && HOVER=60
if [ "$CONFIG" = walk ]; then
  dxd "cd /home/ubuntu/skyfetch && source ros2_ws/install/setup.bash && timeout 400 python3 scripts/s2_walk.py $cin/walk.json $cin/flight.json \
       > $cin/walk.log 2>&1"
fi
set +e
dx "cd /home/ubuntu/skyfetch && timeout 400 python3 scripts/s2_first_flight.py $cin/flight.json --hover $HOVER" > "$out/flight.log" 2>&1
rc=$?
if [ "$CONFIG" = walk ]; then
  for i in $(seq 120); do grep -q '^{' "$out/walk.log" 2>/dev/null && break; sleep 1; done
  tail -1 "$out/walk.log"
  python3 -c "import json,sys; r=json.load(open('$out/walk.json')); sys.exit(0 if r.get('complete') and not r.get('fall') else 1)" || rc=7
fi
set -e
if [ "$GZ_MODEL" != x500_0 ]; then
  for i in $(seq 50); do [ -s "$out/cam_frames_40s.txt" ] && [ -s "$out/depth_frames_40s.txt" ] && break; sleep 1; done
fi
[ "$GZ_MODEL" != x500_0 ] && dx "for p in \$(pgrep -f 'gz sim'); do grep -oE '[a-z0-9_]*(d3d12|swrast|llvmpipe|dxcore|libGLX_nvidia|libEGL_mesa)[a-z0-9_.]*' /proc/\$p/maps; done | sort -u" \
  > "$out/render_libs.txt" 2>&1 || true
dx "gz model -m $GZ_MODEL -p" > "$out/gz_pose_end.txt" 2>&1 || true
tail -1 "$out/flight.log"
echo "flight rc=$rc"
{
  echo "config=$CONFIG model=$MODEL rc=$rc wall_s=$(( $(date +%s) - t0 ))"
  scripts/host_summary.sh "$out/host.tsv"   # host_summary
  echo "wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv")"
  echo "wsl_avail_min_mb=$(awk 'NR>1{if(m==""||$3<m)m=$3}END{print m}' "$out/ram.tsv")"
  echo "container_mem_samples=$(awk 'NR>1 && $4!="-"{print $4}' "$out/ram.tsv" | sort -h | tail -1) (max)"
  [ -f "$out/cam_frames_40s.txt" ] && echo "camera_frames_40s_wall rgb=$(cat "$out/cam_frames_40s.txt") depth=$(cat "$out/depth_frames_40s.txt")"
  [ -f "$out/render_libs.txt" ] && echo "render_libs: $(tr '\n' ' ' < "$out/render_libs.txt")"
  [ -f "$out/gpu.csv" ] && echo "gpu_mem_used_peak_mib=$(awk -F', ' '{if($2>m)m=$2}END{print m}' "$out/gpu.csv") gpu_util_peak_pct=$(awk -F', ' '{if($3>m)m=$3}END{print m}' "$out/gpu.csv")"
  echo "process_rss_peak_kb:"; awk -F'\t' '{if($3>m[$2])m[$2]=$3}END{for(k in m)print "  "k, m[k]}' "$out/procs.tsv" | sort -k2 -rn | head -8
} | tee "$out/summary.txt"
exit $rc
