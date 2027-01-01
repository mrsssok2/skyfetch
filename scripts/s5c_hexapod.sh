#!/usr/bin/env bash
# S5c hexapod phase (design.md §12.18): skyfetch_lab at the 1 ms step (the arm runs only at 1 ms), the world state at the
# END of the drone phase (objects at their gz poses, a static stand-in for the landed drone), the hexapod at home.
# The robot gets only the handoff (scripts/s5c_hexapod.py). ONE container, under the shared lock.
#   scripts/s5c_hexapod.sh DRONE_DIR OUT_DIR
set -euo pipefail
LIDAR=false; { [ "${UGV_DOOR_CROSSING:-false}" = true ] || [ "${UGV_LIDAR_GUARD:-false}" = true ]; } && LIDAR=true   # own 2D lidar: door edges + stop guard
cd "$(dirname "$0")/.."
DRONE=${1:?drone phase dir}; out=${2:?out dir}
IMAGE=skyfetch/px4:jazzy-v1.17.0
NAME=skyfetch_s5c_$$
REPO=$(pwd)
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s5c_hexapod" || exit 1
mkdir -p "$out"
cin=/home/ubuntu/skyfetch/$out
din=/home/ubuntu/skyfetch/$DRONE
cleanup() {
  kill "${sampler:-}" "${psamp:-}" "${hostmon:-}" 2>/dev/null || true
  if [ "${BOX_NATIVE:-false}" = true ]; then native_cleanup; return; fi   # flag box_native_exec
  docker logs "$NAME" > "$out/container.log" 2>&1 || true
  docker stop -t 5 "$NAME" > /dev/null 2>&1 || true            # only the container this script started
  docker rm "$NAME" > /dev/null 2>&1 || true
}
trap cleanup EXIT
if [ "${BOX_NATIVE:-false}" = true ]; then                     # flag box_native_exec: rented box, no Docker
  source scripts/lib_native.sh; NATIVE_PGIDS=$out/native_pgids.txt; : > "$NATIVE_PGIDS"; NAME=""
  native_env ROS_DOMAIN_ID=11 GZ_PARTITION=skyfetch_s5c \
    GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/home/ubuntu/skyfetch/sim/models/objects:/opt/px4/Tools/simulation/gz/models
else
docker run -d --name "$NAME" --init --memory 6g --network none \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib \
  -e ROS_DOMAIN_ID=11 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=skyfetch_s5c \
  -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/home/ubuntu/skyfetch/sim/models/objects:/opt/px4/Tools/simulation/gz/models \
  -v "$REPO":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
fi
scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
scripts/host_monitor.sh "$out/host.tsv" 5 & hostmon=$!   # host log (user 2026-12-21: d2 freeze)
PSX="docker exec $NAME"; [ "${BOX_NATIVE:-false}" = true ] && PSX=""
( while true; do $PSX ps -eo rss=,comm= 2>/dev/null | sort -rn | head -8 | \
    awk -v t="$(date +%s)" '{printf "%s\t%s\t%s\n", t, $2, $1}' >> "$out/procs.tsv"; sleep 5; done ) & psamp=$!
if [ "${BOX_NATIVE:-false}" != true ]; then                    # native: dx / dxd from scripts/lib_native.sh
dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
fi
dx "bash /home/ubuntu/skyfetch/scripts/s2_spawn_hexapod.sh $cin build" || { echo "workspace build failed"; exit 4; }
t0=$(date +%s)
dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && gz sim -s -r --headless-rendering \
     /home/ubuntu/skyfetch/sim/worlds/skyfetch_lab_1ms.sdf > $cin/gz.log 2>&1"
for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/skyfetch_lab/clock" && break; sleep 1; done
echo "gz up after $(( $(date +%s) - t0 )) s"
# world state at the end of the drone phase: objects (gz poses) + the landed drone (static stand-in)
python3 - "$DRONE" > "$out/spawn.tsv" <<'PY'
import re, sys
d = sys.argv[1]
sdf = {l.split("\t")[0]: l.split("\t")[1] for l in open(f"{d}/objects.tsv") if not l.startswith("ARGS")}
txt = open(f"{d}/object_poses_end.txt").read()
for name, xyz, rpy in re.findall(r"== (\S+)\n.*?\[\s*([-\d.e ]+)\]\s*\n\s*\[\s*([-\d.e ]+)\]", txt, re.S):
    print("\t".join([name, sdf[name], *xyz.split(), *rpy.split()]))
m = re.search(r"\[\s*([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)\s*\]\s*\n\s*\[\s*([-\d.e]+)\s+([-\d.e]+)\s+([-\d.e]+)", open(f"{d}/gz_pose_end.txt").read())
x, y, z, r, p, yw = m.groups()
print("\t".join(["drone_proxy", "/home/ubuntu/skyfetch/sim/models/drone_proxy/model.sdf", x, y, "0", "0", "0", yw]))
PY
[ "$(wc -l < "$out/spawn.tsv")" -ge 2 ] || { echo "world state of the drone phase not readable"; exit 8; }
while IFS=$'\t' read -r n f x y z r p yw; do
  q=$(python3 -c "
import math; r,p,y=$r,$p,$yw
cr,sr,cp,sp,cy,sy=math.cos(r/2),math.sin(r/2),math.cos(p/2),math.sin(p/2),math.cos(y/2),math.sin(y/2)
print(f'x: {sr*cp*cy-cr*sp*sy}, y: {cr*sp*cy+sr*cp*sy}, z: {cr*cp*sy-sr*sp*cy}, w: {cr*cp*cy+sr*sp*sy}')")
  dx "gz service -s /world/skyfetch_lab/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
      --req 'sdf_filename: \"$f\" name: \"$n\" pose: {position: {x: $x, y: $y, z: $z}, orientation: {$q}}'" \
      >> "$out/spawn_objects.txt" 2>&1 || { echo "spawn $n failed"; exit 8; }
done < "$out/spawn.tsv"
if [ "${HELDOUT:-false}" = true ]; then echo "spawned: $(wc -l < "$out/spawn.tsv") models (held-out: details hidden)"   # INC-2026-12-23-07
else echo "spawned: $(cut -f1,3,4 "$out/spawn.tsv" | tr '\t\n' ' ;')"; fi
if [ "${DEMO_FILM:-false}" = true ]; then                       # flag demo_film (DEMO ONLY): as in s3_run.sh
  dx "gz service -s /world/skyfetch_lab/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
      --req 'sdf_filename: \"/home/ubuntu/skyfetch/sim/models/film_camera/model.sdf\" name: \"film_camera\" pose: {position: {x: 1.0, y: 1.6, z: 4.2}}'" \
      >> "$out/spawn_objects.txt" 2>&1 || { echo "spawn film_camera failed"; exit 8; }
  dxd "ros2 run ros_gz_bridge parameter_bridge /film/image@sensor_msgs/msg/Image[gz.msgs.Image /world/skyfetch_lab/set_pose@ros_gz_interfaces/srv/SetEntityPose > $cin/bridge_film.log 2>&1"
  dxd "cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash && ros2 run skyfetch_uav film_recorder --ros-args -p out:=$cin/film > $cin/film_recorder.log 2>&1"
  dxd "cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash && ros2 run skyfetch_uav film_cameraman --ros-args -p odom_topic:=/odom/ground_truth -p start_x:=1.0 -p start_y:=3.0 > $cin/film_cameraman.log 2>&1"
  echo "demo_film: film camera spawned"
fi
dxd "ros2 run ros_gz_bridge parameter_bridge /world/skyfetch_lab/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
     /wrist_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image /wrist_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
     /wrist_camera/trigger@std_msgs/msg/Bool]gz.msgs.Boolean \
     --ros-args -r /world/skyfetch_lab/clock:=/clock > $cin/bridge.log 2>&1"
dxd "cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash && export PYTHONPATH=/home/ubuntu/skyfetch/third_party/gurdy_core:\$PYTHONPATH && \
     ros2 launch skyfetch_bringup spawn_hexapod.launch.py world:=skyfetch_lab x:=1.0 y:=3.0 sensors:=true lidar:=$LIDAR > $cin/hexapod.log 2>&1"
for i in $(seq 120); do dx "ros2 control list_controllers 2>/dev/null | grep -q 'arm_controller.*active'" && break; sleep 1; done
dx "ros2 control list_controllers" > "$out/controllers.txt" 2>&1 || true
grep -q "arm_controller.*active" "$out/controllers.txt" || { echo "arm controller not active"; tail -20 "$out/hexapod.log"; exit 5; }
sleep 8
# design.md §12.19: the carry walks with gurdy2's policy (IMU bridge + policy node, as S2c)
bridge_start() { dxd "echo \$\$ > /tmp/bridge_odom.pid; exec ros2 run ros_gz_bridge parameter_bridge /imu@sensor_msgs/msg/Imu[gz.msgs.IMU /model/gurdy/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan --ros-args -r /model/gurdy/odometry:=/odom/ground_truth > $cin/bridge_imu.log 2>&1"; }
bridge_start
dxd "cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash && export PYTHONPATH=/home/ubuntu/skyfetch/third_party/gurdy_core:\$PYTHONPATH \
     && ros2 run gurdy_policy policy_node --ros-args -p model:=/home/ubuntu/skyfetch/models/policy/terrain_dr2_15M.onnx \
     > $cin/policy.log 2>&1"
for i in $(seq 60); do grep -q "policy node: mode=" "$out/policy.log" 2>/dev/null && break; sleep 1; done
grep -q "policy node: mode=" "$out/policy.log" || { echo "policy node did not start"; tail -20 "$out/policy.log"; exit 4; }
sleep 5
echo "spawn fold: $(grep -o 'Goal finished with status: [A-Z]*' "$out/hexapod.log" | tail -1)"
# reliability pass (user 2026-12-22): the odometry feed must be there before the hexapod moves; restart the bridge
# (its own PID from the pidfile) once; still missing -> an honest infrastructure failure, the robot never walks blind
check_odom() { dx "cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash && timeout 20 ros2 topic echo --once /odom/ground_truth > /dev/null 2>&1"; }
if ! check_odom; then
  echo "odometry feed missing: restarting the bridge once"
  dx "kill \$(cat /tmp/bridge_odom.pid) 2>/dev/null; sleep 2"
  bridge_start
  sleep 5
  if ! check_odom; then
    echo "odometry feed still missing after the bridge restart: FAILED_INFRA_NO_ODOMETRY"
    python3 - "$out/hexapod.json" <<'PYO'
import json, sys
json.dump({"chain": {"result": "FAILED_INFRA_NO_ODOMETRY", "why": "no /odom/ground_truth before the hexapod phase, also after one bridge restart",
                     "phases": [], "events": []}}, open(sys.argv[1], "w"), indent=1)
PYO
    exit 0
  fi
fi
set +e
dx "cd /home/ubuntu/skyfetch && source ros2_ws/install/setup.bash && UGV_DOOR_CROSSING=${UGV_DOOR_CROSSING:-false} UGV_WRIST_YAW=${UGV_WRIST_YAW:-false} HELD_PER_CLASS=${HELD_PER_CLASS:-false} UGV_UNKNOWN_BLOCKED=${UGV_UNKNOWN_BLOCKED:-false} UGV_LIDAR_GUARD=${UGV_LIDAR_GUARD:-false} PEOPLE_INPUT=${PEOPLE_INPUT:-false} CARRY_SMOOTH=${CARRY_SMOOTH:-false} HELD_FINGERS_FIRST=${HELD_FINGERS_FIRST:-false} WALK_FINE=${WALK_FINE:-0} WRIST_YAW_SQUARE=${WRIST_YAW_SQUARE:-false} GRIP_REGRASP=${GRIP_REGRASP:-false} HANDOFF_OWN_POSITION=${HANDOFF_OWN_POSITION:-false} PUT_DOWN_SETTLE=${PUT_DOWN_SETTLE:-false} DEV_SWING_KICK=${DEV_SWING_KICK:-0} timeout 7000 python3 scripts/s5c_hexapod.py $cin $din" \
  > "$out/run.log" 2>&1
rc=$?
set -e
if [ "${HELDOUT:-false}" = true ]; then echo "result written to hexapod.json (held-out: not printed)"
else grep -a '^RESULT' "$out/run.log" | cut -c1-3000 || { tail -20 "$out/run.log"; true; }; fi
{
  echo "rc=$rc wall_s=$(( $(date +%s) - t0 ))"
  scripts/host_summary.sh "$out/host.tsv"   # host_summary
  echo "wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv")"
  echo "wsl_avail_min_mb=$(awk 'NR>1{if(m==""||$3<m)m=$3}END{print m}' "$out/ram.tsv")"
  echo "container_peak_mib=$(awk 'NR>1 && $4!="-"{gsub("MiB","",$4); if($4+0>m)m=$4+0}END{print m}' "$out/ram.tsv")"
} | tee "$out/summary.txt"
exit $rc
