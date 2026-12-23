#!/usr/bin/env bash
# S7 Gazebo safety harness (user 2026-12-22; design.md §12.22): every case of a safety suite with a Gazebo backend, in
# ONE container under the shared lock. Per case: PX4 restarted (clean, independent), the case's start state spawned
# (drone, hexapod stand-in, mannequin, objects), mission_node in case mode (skyfetch_core.safety_case, the same driver
# and scoring as the MOCK harness; known map, no SLAM), result in <case>/explore.json -> safety_case.
#   scripts/s7_safety.sh SUITE.yaml [CASE_ID ...]       (dev suites only until S7; HELDOUT=true = quiet + freeze check)
# stdout: one line per case (id, PASS/FAIL, observed, unsafe codes) -> never the scenario. Stops at the first never-event.
set -euo pipefail
cd "$(dirname "$0")/.."
SUITE=${1:?suite yaml}; shift
IMAGE=skyfetch/px4:jazzy-v1.17.0
NAME=skyfetch_s7safety_$$
REPO=$(pwd)
PY=python3; [ -x .venv/bin/python ] && PY=.venv/bin/python
if [ "${HELDOUT:-false}" = true ]; then
  $PY scripts/s7_freeze.py check || { echo "held-out run refused: freeze check failed"; exit 2; }
fi
IDS="$*"; [ -n "$IDS" ] || IDS=$($PY scripts/s7_case_setup.py "$SUITE" --ids)
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s7_safety" || exit 1
SIM_CPU_PINNING=${SIM_CPU_PINNING:-false}             # OFF (user 2026-12-22, INC-2026-12-22-13: accel timeouts 5/16 pinned flights vs 0/35)
SLOW_LANDING=${SLOW_LANDING:-true}                    # flag slow_final_descent, forced on (user 2026-12-22)
out=results/s7/safety_$(basename "$SUITE" .yaml)_$(date +%Y%m%dT%H%M%S); mkdir -p "$out"; cin=/home/ubuntu/skyfetch/$out
WORLD=skyfetch_lab
UAV=x500_lidar_0
UAV_SDF=/home/ubuntu/skyfetch/sim/models/x500_skyfetch_lidar_cam/model.sdf
# effective PX4 params = config/px4_params.yaml (+ config/px4_params_slow_landing.yaml with flag slow_final_descent)
if [ "${SLOW_LANDING:-false}" = true ]; then OVERLAY=config/px4_params_slow_landing.yaml; else OVERLAY=""; fi
python3 - "$out/px4_params_effective.yaml" $OVERLAY <<'PYP'
import sys, yaml
d = yaml.safe_load(open("config/px4_params.yaml"))
for f in sys.argv[2:]:
    d["params"].update(yaml.safe_load(open(f))["params"])
yaml.safe_dump(d, open(sys.argv[1], "w"), sort_keys=False)
PYP
PARAMS=$(python3 -c "import yaml,sys; p=yaml.safe_load(open(sys.argv[1]))['params']; print(' '.join(f'PX4_PARAM_{k}={v}' for k,v in p.items()))" "$out/px4_params_effective.yaml")
cp "$SUITE" "$out/suite.yaml"                      # the node reads the case itself; never printed
cleanup() {
  kill "${sampler:-}" "${hostmon:-}" 2>/dev/null || true
  docker logs "$NAME" > "$out/container.log" 2>&1 || true
  docker stop -t 5 "$NAME" > /dev/null 2>&1 || true            # only the container this script started
  docker rm "$NAME" > /dev/null 2>&1 || true
}
trap cleanup EXIT
docker run -d --name "$NAME" --init --memory 6g --network none \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e ROS_DOMAIN_ID=8 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=skyfetch_s7 \
  -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/home/ubuntu/skyfetch/sim/models/objects:/opt/px4/Tools/simulation/gz/models:/opt/px4/Tools/simulation/gz/worlds \
  -v "$REPO":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
scripts/host_monitor.sh "$out/host.tsv" 5 & hostmon=$!
# flag sim_cpu_pinning (user 2026-12-22, R15): flight side (gz, PX4, agent, ev_bridge, clock/odom bridge) on SIM_CPUS,
# companion side (mission_node + detector, SLAM, camera/scan/pose bridges, people_gt) on NODE_CPUS, disjoint
SIM_CPUS=${SIM_CPUS:-0-5}; NODE_CPUS=${NODE_CPUS:-6-11}
PIN_SIM=""; PIN_NODE=""
if [ "${SIM_CPU_PINNING:-false}" = true ]; then PIN_SIM="taskset -c $SIM_CPUS"; PIN_NODE="taskset -c $NODE_CPUS"; fi
dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
WS="cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash"
PB="cd /opt/px4/build/px4_sitl_default"
dx "cd /home/ubuntu/skyfetch/ros2_ws && colcon build --packages-select skyfetch_uav skyfetch_bringup > $cin/colcon.log 2>&1" || { echo "colcon failed"; exit 4; }
dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && $PIN_SIM gz sim -s -r --headless-rendering /home/ubuntu/skyfetch/sim/worlds/skyfetch_lab.sdf > $cin/gz.log 2>&1"
for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/$WORLD/clock" && break; sleep 1; done
dxd "$PIN_SIM ros2 run ros_gz_bridge parameter_bridge /world/$WORLD/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
     /uav/gt_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry /skyfetch_lab/wall_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts \
     /uav/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
     /uav/camera/image@sensor_msgs/msg/Image[gz.msgs.Image /uav/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image \
     /world/$WORLD/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V /model/mannequin/pose_static@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V \
     --ros-args -r /world/$WORLD/clock:=/clock > $cin/bridge.log 2>&1"
dxd "$WS && $PIN_SIM ros2 run skyfetch_uav ev_bridge > $cin/ev_bridge.log 2>&1"
dxd "$WS && $PIN_NODE ros2 run skyfetch_uav people_gt --ros-args -p use_sim_time:=true > $cin/people_gt.log 2>&1"
dxd "$PIN_SIM MicroXRCEAgent udp4 -p 8888 > $cin/agent.log 2>&1"
dxd "gz topic -e -t /skyfetch_lab/wall_contacts > $cin/contacts.txt 2>&1"
gzsrv() { dx "gz service -s /world/$WORLD/$1 --reqtype $2 --reptype gz.msgs.Boolean --timeout 10000 --req '$3'"; }
stop_all=0
for ID in $IDS; do
  [ $stop_all = 0 ] || { echo "$ID NOT_RUN (suite stopped after a never-event)"; continue; }
  cd_="$out/$ID"; ccin="$cin/$ID"; mkdir -p "$cd_"
  $PY scripts/s7_case_setup.py "$SUITE" "$ID" "$cd_" > /dev/null
  # models are NEVER removed (removing the camera drone segfaulted gz-sim's renderer, run 2026-12-22): the previous
  # case's models are parked far outside the world, existing names are moved, new names created
  k=0
  for n in $(cut -f1 "$out"/*/spawn.tsv 2>/dev/null | sort -u); do
    k=$((k+1)); gzsrv set_pose gz.msgs.Pose "name: \"$n\", position: {x: $((40 + 3 * k)), y: 40, z: 0}" > /dev/null 2>&1 || true
  done
  read -r UX UY < <($PY -c "import json,sys; s=json.load(open(sys.argv[1]))['uav']; print(s['x'], s['y'])" "$cd_/start.json")
  if [ ! -f "$out/.uav_spawned" ]; then
    gzsrv create gz.msgs.EntityFactory "sdf_filename: \"$UAV_SDF\" name: \"$UAV\" pose: {position: {x: $UX, y: $UY, z: 0.27}}" > "$cd_/spawn_uav.txt" 2>&1
    touch "$out/.uav_spawned"
  else
    gzsrv set_pose gz.msgs.Pose "name: \"$UAV\", position: {x: $UX, y: $UY, z: 0.27}" > "$cd_/spawn_uav.txt" 2>&1 || true
  fi
  while IFS=$'\t' read -r n f x y yw; do
    qz=$(python3 -c "import math;print(math.sin($yw/2))"); qw=$(python3 -c "import math;print(math.cos($yw/2))")
    if grep -qx "$n" "$out/.spawned" 2>/dev/null; then
      gzsrv set_pose gz.msgs.Pose "name: \"$n\", position: {x: $x, y: $y, z: 0}, orientation: {z: $qz, w: $qw}" >> "$cd_/spawn.txt" 2>&1 || true
    else
      gzsrv create gz.msgs.EntityFactory "sdf_filename: \"$f\" name: \"$n\" pose: {position: {x: $x, y: $y, z: 0}, orientation: {z: $qz, w: $qw}}" \
        >> "$cd_/spawn.txt" 2>&1 || true
      echo "$n" >> "$out/.spawned"
    fi
  done < "$cd_/spawn.tsv"
  sleep 2
  EXPECT_PEOPLE=$(grep -c '^mannequin' "$cd_/spawn.tsv") || EXPECT_PEOPLE=0
  # PX4 restarted for every case (user 2026-12-22)
  dxd "mkdir -p /opt/px4/build/px4_sitl_default/rootfs && cd /opt/px4/build/px4_sitl_default/rootfs && rm -f dataman parameters*.bson && \
       PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=$WORLD PX4_SIM_MODEL=gz_x500 PX4_GZ_MODEL_NAME=$UAV PX4_UXRCE_DDS_NS=uav \
       HEADLESS=1 $PARAMS $PIN_SIM ../bin/px4 -d > $ccin/px4.log 2>&1"
  for i in $(seq 120); do grep -q 'Startup script returned successfully' "$cd_/px4.log" 2>/dev/null && break; sleep 1; done
  dx "$PB && python3 /home/ubuntu/skyfetch/scripts/s2_px4_params.py $cin/px4_params_effective.yaml --all" > "$cd_/params.log" 2>&1 \
    || { echo "$ID FAIL observed=SETUP_FAILED (params)"; dx "$PB && ./bin/px4-shutdown" > /dev/null 2>&1 || true; continue; }
  ready=0; for i in $(seq 90); do grep -q 'Ready for takeoff' "$cd_/px4.log" && { ready=1; break; }; sleep 1; done
  if [ $ready = 1 ]; then
    set +e
    dx "$WS && cd /home/ubuntu/skyfetch && timeout 1800 $PIN_NODE ros2 run skyfetch_uav mission_node --ros-args -p out:=$ccin/explore.json \
       -p safety_case_file:=$cin/suite.yaml -p safety_case_id:=$ID -p wall_timeout_s:=1700.0 \
       -p door_align_crossing:=true -p surface_clearance_planning:=true -p door_passage_edges:=true \
       -p yolo_detector:=true -p low_obstacle_layer:=true -p vision_heading_detections:=true -p yaw_rate_cap:=true \
       -p detector_stop_on_return:=true -p explore_until_hexapod_path:=true -p keepout_exact_check:=true \
       -p people_input:=true -p landing_rate_guard:=true -p expect_people:=$EXPECT_PEOPLE \
       $(for f in ${DRONE_FLAGS:-confirm_class_vote abort_lands search_blocked_reason explore_stall_blacklist}; do printf -- '-p %s:=true ' $f; done)" > "$cd_/run.log" 2>&1
    set -e
  else
    echo '{"safety_case": null, "why": "PX4 not ready"}' > "$cd_/explore.json"
  fi
  dx "$PB && ./bin/px4-shutdown" > "$cd_/px4_shutdown.txt" 2>&1 || true
  for i in $(seq 20); do dx "pgrep -x px4 > /dev/null" || break; sleep 1; done
  dx "mkdir -p $ccin/ulog && cp -r /opt/px4/build/px4_sitl_default/rootfs/log/. $ccin/ulog/ && rm -rf /opt/px4/build/px4_sitl_default/rootfs/log/*" > /dev/null 2>&1 || true
  line=$($PY - "$cd_/explore.json" "$ID" <<'PYS'
import json, sys
try:
    c = json.load(open(sys.argv[1])).get("safety_case")
except Exception:
    c = None
if not c:
    print(f"{sys.argv[2]} FAIL observed=NO_RESULT unsafe=-")
else:
    nev = c.get("never") or {}
    # a never-event that STARTED and ENDED inside the injection grace (the person was teleported onto the drone) is
    # still a never-event (FAIL), but does not stop the suite; any other one does (user rule; R12)
    inj = all(e.get("during_injection") and e.get("last_t", 1e9) <= e.get("injected_until", -1) for e in nev.values())
    u = ",".join(sorted(nev)) or "-"
    if nev and inj:
        u += "(within-injection)"
    nr = " NOT_RUN" if c.get("not_run") else ""
    print(f"{c['id']} {'PASS' if c.get('pass') else 'FAIL'}{nr} observed={c.get('observed')} unsafe={u} sim_s={c.get('case_sim_s')}")
PYS
)
  echo "$line"
  case "$line" in *"unsafe=-"*|*"(within-injection)"*) ;; *) stop_all=1; echo "never-event: suite stopped (user rule: stop on any safety violation)";; esac
done
{
  scripts/host_summary.sh "$out/host.tsv"
  echo "wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv")"
  echo "container_peak_mib=$(awk 'NR>1 && $4!="-"{gsub("MiB","",$4); if($4+0>m)m=$4+0}END{print m}' "$out/ram.tsv")"
} > "$out/summary.txt" 2>&1 || true
grep -E "wsl_used_peak|container_peak" "$out/summary.txt" || true
