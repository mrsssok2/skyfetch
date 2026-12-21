#!/usr/bin/env bash
# S4a detector measurement (S4 plan A7, user-approved 2026-12-21): Gazebo only (no PX4), ONE container, under the shared
# lock for the whole run. World sim/worlds/skyfetch_lab.sdf + the user's dev objects (tests/dev/s4_dev_v1.yaml; gurdy3
# models in sim/models/objects) + the camera-only rig (sim/models/skyfetch_cam_rig) moved by set_pose
# (scripts/s4a_rig.py). Output: results/s4/rig_<ts>/ (frames.jsonl, summary.json, samples/, ram.tsv, procs.tsv, ...)
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE=skyfetch/px4:jazzy-v1.17.0
NAME=skyfetch_s4a_$$
REPO=$(pwd)
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s4a_rig" || exit 1
out=results/s4/rig${RIG_TAG:-}_$(date +%Y%m%dT%H%M%S); mkdir -p "$out"
cin=/home/ubuntu/skyfetch/$out
WORLD=skyfetch_lab

cleanup() {
  kill "${sampler:-}" "${psamp:-}" "${gpus:-}" 2>/dev/null || true
  docker logs "$NAME" > "$out/container.log" 2>&1 || true
  docker stop -t 5 "$NAME" > /dev/null 2>&1 || true            # only the container this script started
  docker rm "$NAME" > /dev/null 2>&1 || true
}
trap cleanup EXIT

docker run -d --name "$NAME" --init --memory 6g --network none \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib \
  -e ROS_DOMAIN_ID=8 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=skyfetch_s4a \
  -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/home/ubuntu/skyfetch/sim/models/objects:/opt/px4/Tools/simulation/gz/models \
  -v "$REPO":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
echo "container $NAME started"
scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
( while true; do docker exec "$NAME" ps -eo rss=,comm= 2>/dev/null | sort -rn | head -10 | \
    awk -v t="$(date +%s)" '{printf "%s\t%s\t%s\n", t, $2, $1}' >> "$out/procs.tsv"; sleep 5; done ) & psamp=$!
( while true; do nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader,nounits 2>/dev/null \
    | awk -v t="$(date +%s)" '{print t", "$0}' >> "$out/gpu.csv"; sleep 5; done ) & gpus=$!

dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
t0=$(date +%s)
dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && gz sim -s -r --headless-rendering \
     /home/ubuntu/skyfetch/sim/worlds/skyfetch_lab.sdf > $cin/gz.log 2>&1"
for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/$WORLD/clock" && break; sleep 1; done
echo "gz up after $(( $(date +%s) - t0 )) s"

spawn() {   # name sdf x y z yaw
  dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
      --req 'sdf_filename: \"$2\" name: \"$1\" pose: {position: {x: $3, y: $4, z: $5}, orientation: {z: $(python3 -c "import math;print(math.sin($6/2))"), w: $(python3 -c "import math;print(math.cos($6/2))")}}'" \
      >> "$out/spawn.txt" 2>&1 || { echo "spawn $1 failed"; exit 4; }
}
python3 - > "$out/objects.tsv" <<'PY'
import yaml
for o in yaml.safe_load(open("tests/dev/s4_dev_v1.yaml"))["objects"]:
    m = "chair_brown" if o["class"] == "chair" else f"small_{o['class']}_{o['color']}"
    print(f"obj_{o['class']}_{o['color'] or 'none'}\t/home/ubuntu/skyfetch/sim/models/objects/{m}/model.sdf\t{o['x']}\t{o['y']}\t{o.get('yaw_deg', 0) * 3.141592653589793 / 180}")
PY
while IFS=$'\t' read -r n f x y yaw; do spawn "$n" "$f" "$x" "$y" 0 "$yaw"; done < "$out/objects.tsv"
spawn skyfetch_cam_rig /home/ubuntu/skyfetch/sim/models/skyfetch_cam_rig/model.sdf 1 1 1 0
sleep 3
dx "gz model --list" > "$out/models.txt" 2>&1 || true
for n in $(cut -f1 "$out/objects.tsv"); do echo "== $n"; dx "gz model -m $n -p" 2>&1 | grep -A2 "Pose"; done > "$out/object_poses.txt" || true
dxd "ros2 run ros_gz_bridge parameter_bridge /world/$WORLD/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
     /uav/camera/image@sensor_msgs/msg/Image[gz.msgs.Image /uav/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image \
     --ros-args -r /world/$WORLD/clock:=/clock > $cin/bridge.log 2>&1"
set +e
dx "cd /home/ubuntu/skyfetch && PYTHONPATH=/home/ubuntu/skyfetch:\$PYTHONPATH timeout 7200 python3 scripts/s4a_rig.py $cin ${RIG_ARGS:-}" \
  > "$out/run.log" 2>&1
rc=$?
set -e
grep -a "SUMMARY" "$out/run.log" | tail -1 | cut -c1-4000
{
  echo "mode=s4a_rig rc=$rc wall_s=$(( $(date +%s) - t0 ))"
  echo "wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv")"
  echo "wsl_avail_min_mb=$(awk 'NR>1{if(m==""||$3<m)m=$3}END{print m}' "$out/ram.tsv")"
  echo "container_peak_mib=$(awk 'NR>1 && $4!="-"{gsub("MiB","",$4); if($4+0>m)m=$4+0}END{print m}' "$out/ram.tsv")"
  echo "gpu_mem_used_peak_mib=$(awk -F', ' '{if($2>m)m=$2}END{print m}' "$out/gpu.csv") (whole GPU)"
  echo "process_rss_peak_mb:"; awk -F'\t' '{if($3>m[$2])m[$2]=$3}END{for(k in m)printf "  %s %d\n", k, m[k]/1024}' "$out/procs.tsv" | sort -k2 -rn | head -8
} | tee "$out/summary.txt"
exit $rc
