#!/usr/bin/env bash
# S7 build smoke (GAZEBO, user 2026-12-22), one container under the lock:
#  1. spawn every object model (object_models.all_models) in skyfetch_lab, 4 per room row, check each exists
#  2. people_gt publishes the mannequin on /skyfetch/people
#  3. PX4: SIM_BAT_* params exist; setting SIM_BAT_MIN_PCT + SIM_BAT_DRAIN moves PX4's own battery_status;
#     a PX4 shutdown command exists (per-case restart)
# Output: results/s7/smoke_<ts>/ (smoke.json, logs, ram.tsv, host.tsv)
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE=skyfetch/px4:jazzy-v1.17.0
NAME=skyfetch_s7smoke_$$
REPO=$(pwd)
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s7_smoke" || exit 1
out=results/s7/smoke_$(date +%Y%m%dT%H%M%S); mkdir -p "$out"; cin=/home/ubuntu/skyfetch/$out
WORLD=skyfetch_lab
cleanup() {
  kill "${sampler:-}" "${hostmon:-}" 2>/dev/null || true
  docker logs "$NAME" > "$out/container.log" 2>&1 || true
  docker stop -t 5 "$NAME" > /dev/null 2>&1 || true            # only the container this script started
  docker rm "$NAME" > /dev/null 2>&1 || true
}
trap cleanup EXIT
docker run -d --name "$NAME" --init --memory 6g --network none \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e ROS_DOMAIN_ID=9 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=skyfetch_s7s \
  -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/home/ubuntu/skyfetch/sim/models/objects:/opt/px4/Tools/simulation/gz/models:/opt/px4/Tools/simulation/gz/worlds \
  -v "$REPO":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
scripts/host_monitor.sh "$out/host.tsv" 5 & hostmon=$!
dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
WS="cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash"
dx "cd /home/ubuntu/skyfetch/ros2_ws && colcon build --packages-select skyfetch_uav skyfetch_bringup > $cin/colcon.log 2>&1" || { echo "colcon failed"; exit 4; }
dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && gz sim -s -r --headless-rendering /home/ubuntu/skyfetch/sim/worlds/skyfetch_lab.sdf > $cin/gz.log 2>&1"
for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/$WORLD/clock" && break; sleep 1; done
python3 - > "$out/models.tsv" <<'PY'
import sys
sys.path.insert(0, ".")
from skyfetch_core.object_models import all_models
xs = [0.8 + 0.9 * k for k in range(8)]
ys = [1.9, 2.8, 4.9, 5.8]                      # clear of the pad (1, 1) and the y = 4 wall
for i, (cls, col, name) in enumerate(all_models()):
    x, y = xs[i % 8], ys[i // 8]
    if name == "mannequin":
        x, y = 7.0, 7.0
    print(f"m{i}_{name}\t/home/ubuntu/skyfetch/sim/models/objects/{name}/model.sdf\t{x}\t{y}")
PY
ok=0; bad=0
while IFS=$'\t' read -r n f x y; do
  [ "$n" = "m27_mannequin" ] || [[ "$n" == *_mannequin ]] && n=mannequin
  dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
      --req 'sdf_filename: \"$f\" name: \"$n\" pose: {position: {x: $x, y: $y, z: 0}}'" >> "$out/spawn.txt" 2>&1 || true
done < "$out/models.tsv"
sleep 3
dx "gz model --list" > "$out/model_list.txt" 2>&1 || true
while IFS=$'\t' read -r n f x y; do [[ "$n" == *_mannequin ]] && n=mannequin
  grep -q -- "- $n\$" "$out/model_list.txt" && ok=$((ok+1)) || { bad=$((bad+1)); echo "missing $n" >> "$out/missing.txt"; }
done < "$out/models.tsv"
echo "models spawned: $ok ok, $bad missing"
dxd "ros2 run ros_gz_bridge parameter_bridge /world/$WORLD/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock /world/$WORLD/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V /model/mannequin/pose_static@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r /world/$WORLD/clock:=/clock > $cin/bridge.log 2>&1"
dxd "$WS && ros2 run skyfetch_uav people_gt --ros-args -p use_sim_time:=true > $cin/people_gt.log 2>&1"
sleep 8
dx "$WS && timeout 15 ros2 topic echo --once /skyfetch/people" > "$out/people_echo.txt" 2>&1 || true
echo "people: $(grep -c 'position' "$out/people_echo.txt" || true) pose(s): $(grep -A2 'position' "$out/people_echo.txt" | tr -s ' \n' ' ' | cut -c1-120)"
dx "$WS && cd /home/ubuntu/skyfetch && timeout 60 python3 scripts/s7_people_probe.py 6.0 7.0" > "$out/people_probe.txt" 2>&1 || true
echo "people probe: $(grep '^{' "$out/people_probe.txt" | tail -1)"
# PX4: battery params + shutdown command (drone spawned on the pad)
UAV=x500_lidar_0
dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
    --req 'sdf_filename: \"/home/ubuntu/skyfetch/sim/models/x500_skyfetch_lidar/model.sdf\" name: \"$UAV\" pose: {position: {x: 1, y: 1, z: 0.27}}'" > "$out/spawn_uav.txt" 2>&1
dxd "mkdir -p /opt/px4/build/px4_sitl_default/rootfs && cd /opt/px4/build/px4_sitl_default/rootfs && \
     PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=$WORLD PX4_SIM_MODEL=gz_x500 PX4_GZ_MODEL_NAME=$UAV HEADLESS=1 ../bin/px4 -d > $cin/px4.log 2>&1"
for i in $(seq 120); do grep -q 'Startup script returned successfully' "$out/px4.log" 2>/dev/null && break; sleep 1; done
PB="cd /opt/px4/build/px4_sitl_default"
dx "$PB && ls bin | grep -E 'px4-(shutdown|param|listener|battery_simulator)$'" > "$out/px4_bins.txt" 2>&1 || true
dx "$PB && ./bin/px4-param show 'SIM_BAT*'" > "$out/sim_bat_params.txt" 2>&1 || true
dx "$PB && ./bin/px4-listener battery_status -n 1 | grep -E 'remaining|voltage_v'" > "$out/battery_before.txt" 2>&1 || true
dx "$PB && ./bin/px4-param set SIM_BAT_MIN_PCT 25 && ./bin/px4-param set SIM_BAT_DRAIN 1" > "$out/battery_set.txt" 2>&1 || true
for k in 2 5 10; do sleep 3; dx "$PB && ./bin/px4-listener battery_status -n 1 | grep -E ' remaining'" >> "$out/battery_after.txt" 2>&1 || true; done
dx "$PB && ./bin/px4-shutdown" > "$out/px4_shutdown.txt" 2>&1 || true
sleep 3
dx "pgrep -fa 'bin/px4' || echo 'px4 not running'" > "$out/px4_after_shutdown.txt" 2>&1 || true
echo "px4 bins: $(tr '\n' ' ' < "$out/px4_bins.txt")"; echo "SIM_BAT: $(grep -cE 'SIM_BAT' "$out/sim_bat_params.txt") params"
echo "battery before: $(tr -s ' \n' ' ' < "$out/battery_before.txt")"; echo "battery after set 25 %: $(tr -s ' \n' ' ' < "$out/battery_after.txt")"
echo "after px4-shutdown: $(cat "$out/px4_after_shutdown.txt" | head -2 | tr '\n' ' ')"
echo "wsl peak: $(awk -F'\t' 'NR>1{print $2}' "$out/ram.tsv" 2>/dev/null | sort -n | tail -1) MB (ram.tsv)"
