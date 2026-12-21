#!/usr/bin/env bash
# Part B step 10 (R13, S4 plan approved 2026-12-21): arm fold at the 4 ms (PX4 default.sdf) and 1 ms (default_1ms.sdf)
# physics steps, hexapod + arm only (no drone), spawned as in S2; scripts/partb_fold.py repeats the fold N times.
# ONE lock for both steps; one container per step. Output: results/partb/fold_<ts>/{4ms,1ms}/
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE=skyfetch/px4:jazzy-v1.17.0
REPO=$(pwd)
N=${N:-3}
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:partb_fold" || exit 1
root=results/partb/fold_$(date +%Y%m%dT%H%M%S); mkdir -p "$root"
NAME=""
cleanup() {
  kill "${sampler:-}" "${psamp:-}" 2>/dev/null || true
  if [ -n "$NAME" ]; then
    docker logs "$NAME" > "$out/container.log" 2>&1 || true
    docker stop -t 5 "$NAME" > /dev/null 2>&1 || true          # only the container this script started
    docker rm "$NAME" > /dev/null 2>&1 || true
  fi
}
trap cleanup EXIT
for step in 4ms 1ms; do
  out=$root/$step; mkdir -p "$out"; cin=/home/ubuntu/skyfetch/$out
  W=/opt/px4/Tools/simulation/gz/worlds/default.sdf; [ $step = 1ms ] && W=/home/ubuntu/skyfetch/sim/worlds/default_1ms.sdf
  echo "world: $W" > "$out/world.txt"
  NAME=skyfetch_partb_$$_$step
  docker run -d --name "$NAME" --init --memory 6g --network none \
    -e ROS_DOMAIN_ID=9 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=skyfetch_partb \
    -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/opt/px4/Tools/simulation/gz/models:/opt/px4/Tools/simulation/gz/worlds \
    -v "$REPO":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
  scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
  ( while true; do docker exec "$NAME" ps -eo rss=,comm= 2>/dev/null | sort -rn | head -8 | \
      awk -v t="$(date +%s)" '{printf "%s\t%s\t%s\n", t, $2, $1}' >> "$out/procs.tsv"; sleep 5; done ) & psamp=$!
  dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
  dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
  dx "bash /home/ubuntu/skyfetch/scripts/s2_spawn_hexapod.sh $cin build" || { echo "workspace build failed"; exit 4; }
  t0=$(date +%s)
  dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && gz sim -s -r --headless-rendering $W > $cin/gz.log 2>&1"
  for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/default/clock" && break; sleep 1; done
  dxd "ros2 run ros_gz_bridge parameter_bridge /world/default/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
       --ros-args -r /world/default/clock:=/clock > $cin/bridge.log 2>&1"
  dx "SENSORS=false bash /home/ubuntu/skyfetch/scripts/s2_spawn_hexapod.sh $cin" || { echo "hexapod spawn failed"; exit 4; }
  echo "$step spawn fold: $(grep -o 'Goal finished with status: [A-Z]*\|exceeding by [0-9.]* seconds' "$out/hexapod.log" | tr '\n' ' ')"
  set +e
  dx "cd /home/ubuntu/skyfetch && source ros2_ws/install/setup.bash && timeout 600 python3 scripts/partb_fold.py $cin/folds.json $N" \
    > "$out/folds.log" 2>&1
  rc=$?
  set -e
  cat "$out/folds.log" | grep '^{' | cut -c1-400
  echo "$step rc=$rc wall_s=$(( $(date +%s) - t0 )) wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv") container_peak_mib=$(awk 'NR>1 && $4!="-"{gsub("MiB","",$4); if($4+0>m)m=$4+0}END{print m}' "$out/ram.tsv")" | tee "$out/summary.txt"
  kill "$sampler" "$psamp" 2>/dev/null || true
  docker logs "$NAME" > "$out/container.log" 2>&1 || true
  docker stop -t 5 "$NAME" > /dev/null 2>&1 || true
  docker rm "$NAME" > /dev/null 2>&1 || true
  NAME=""
done
