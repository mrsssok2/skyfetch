#!/usr/bin/env bash
# INC-2026-12-23-07: in held-out mode (HELDOUT=true, set by s5c_chain.sh / s7_safety.sh) the logs never show scenario content
quiet() { [ "${HELDOUT:-false}" = true ]; }
# S3 Gazebo runs (drone only, 4 ms physics, user 2026-12-20), ONE container, under the shared lock for the whole run.
#   scripts/s3_run.sh doorway     EV axis check + doorway position-hold check (scripts/s3_doorway.py)
#   scripts/s3_run.sh explore     full exploration of skyfetch_lab with lidar + slam_toolbox, return, land (mission_node)
# World sim/worlds/skyfetch_lab.sdf; drone sim/models/x500_skyfetch_lidar spawned on the pad, PX4 attaches to it;
# every config/px4_params.yaml value is set at PX4 start (PX4_PARAM_*), incl. external vision from ground truth.
# Output: results/s3/<mode>_<ts>/ (ram.tsv, procs.tsv, logs, result json, contacts, summary.txt)
set -euo pipefail
cd "$(dirname "$0")/.."
MODE=${1:?doorway|explore}
IMAGE=skyfetch/px4:jazzy-v1.17.0
NAME=skyfetch_s3_$$
REPO=$(pwd)
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s3_$MODE" || exit 1
out=${OUT:-results/s3/${MODE}_$(date +%Y%m%dT%H%M%S)}; mkdir -p "$out"      # OUT: S5c chain runs put the drone phase in their own dir
cin=/home/ubuntu/skyfetch/$out
WORLD=skyfetch_lab
UAV=x500_lidar_0
# S4 (flags yolo_detector / low_obstacle_layer): the drone with lidar + RGB-D camera (sim/models/x500_skyfetch_lidar_cam)
CAM=false; { [ "${YOLO:-false}" = true ] || [ "${LOW_OBST:-false}" = true ]; } && CAM=true
UAV_SDF=/home/ubuntu/skyfetch/sim/models/x500_skyfetch_lidar/model.sdf
[ $CAM = true ] && UAV_SDF=/home/ubuntu/skyfetch/sim/models/x500_skyfetch_lidar_cam/model.sdf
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

cleanup() {
  kill "${sampler:-}" "${psamp:-}" "${hostmon:-}" "${gpus:-}" 2>/dev/null || true
  if [ "${BOX_NATIVE:-false}" = true ]; then native_cleanup; return; fi   # flag box_native_exec
  docker logs "$NAME" > "$out/container.log" 2>&1 || true
  docker stop -t 5 "$NAME" > /dev/null 2>&1 || true            # only the container this script started
  docker rm "$NAME" > /dev/null 2>&1 || true
}
trap cleanup EXIT

if [ "${BOX_NATIVE:-false}" = true ]; then                     # flag box_native_exec: rented box, no Docker
  source scripts/lib_native.sh; NATIVE_PGIDS=$out/native_pgids.txt; : > "$NATIVE_PGIDS"; NAME=""
  native_env ROS_DOMAIN_ID=7 GZ_PARTITION=skyfetch_s3 \
    GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/home/ubuntu/skyfetch/sim/models/objects:/opt/px4/Tools/simulation/gz/models:/opt/px4/Tools/simulation/gz/worlds
  echo "native execution (box_native_exec)"
else
docker run -d --name "$NAME" --init --memory 6g --network none \
  --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -e GALLIUM_DRIVER=d3d12 -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
  -e LD_LIBRARY_PATH=/usr/lib/wsl/lib \
  -e ROS_DOMAIN_ID=7 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e GZ_PARTITION=skyfetch_s3 \
  -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models:/home/ubuntu/skyfetch/sim/models/objects:/opt/px4/Tools/simulation/gz/models:/opt/px4/Tools/simulation/gz/worlds \
  -v "$REPO":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
echo "container $NAME started"
fi
scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
scripts/host_monitor.sh "$out/host.tsv" 5 & hostmon=$!   # host log (user 2026-12-21: d2 freeze)
PSX="docker exec $NAME"; [ "${BOX_NATIVE:-false}" = true ] && PSX=""
( while true; do $PSX ps -eo rss=,comm= 2>/dev/null | sort -rn | head -10 | \
    awk -v t="$(date +%s)" '{printf "%s\t%s\t%s\n", t, $2, $1}' >> "$out/procs.tsv"; sleep 5; done ) & psamp=$!
( while true; do nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader,nounits 2>/dev/null \
    | awk -v t="$(date +%s)" '{print t", "$0}' >> "$out/gpu.csv"; sleep 5; done ) & gpus=$!

# flag sim_cpu_pinning (user 2026-12-22, R15): flight side (gz, PX4, agent, ev_bridge, clock/odom bridge) on SIM_CPUS,
# companion side (mission_node + detector, SLAM, camera/scan/pose bridges, people_gt) on NODE_CPUS, disjoint
SIM_CPUS=${SIM_CPUS:-0-5}; NODE_CPUS=${NODE_CPUS:-6-11}
PIN_SIM=""; PIN_NODE=""
if [ "${SIM_CPU_PINNING:-false}" = true ]; then PIN_SIM="taskset -c $SIM_CPUS"; PIN_NODE="taskset -c $NODE_CPUS"; fi
if [ "${BOX_NATIVE:-false}" != true ]; then                    # native: dx / dxd from scripts/lib_native.sh
dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
fi
WS="cd /home/ubuntu/skyfetch/ros2_ws && source install/setup.bash"

dx "cd /home/ubuntu/skyfetch/ros2_ws && colcon build --packages-select skyfetch_uav skyfetch_bringup > $cin/colcon.log 2>&1" \
  || { echo "colcon failed"; tail -20 "$out/colcon.log"; exit 4; }
t0=$(date +%s)
dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && $PIN_SIM gz sim -s -r --headless-rendering \
     /home/ubuntu/skyfetch/sim/worlds/skyfetch_lab.sdf > $cin/gz.log 2>&1"
for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/$WORLD/clock" && break; sleep 1; done
echo "gz up after $(( $(date +%s) - t0 )) s"
dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
    --req 'sdf_filename: \"$UAV_SDF\" name: \"$UAV\" \
    pose: {position: {x: 1, y: 1, z: 0.27}}'" > "$out/spawn_uav.txt" 2>&1 || { echo "uav spawn failed"; exit 4; }
# optional dev target (user 2026-12-21): TARGET=class,color,x,y -> that object (sim/gen_target.py) standing in the
# world, the mission ASKS for it, and the node's geometric camera sees its centre; pose read back into target_spawn.txt
TARGET_ARGS=""
if [ -n "${TARGET:-}" ]; then
  IFS=, read -r T_CLS T_COL T_X T_Y <<< "$TARGET"
  T_Z=$(python3 sim/gen_target.py "$T_CLS" "$T_COL" "$out/target.sdf") || { echo "unknown target $TARGET"; exit 8; }
  dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
      --req 'sdf_filename: \"$cin/target.sdf\" name: \"skyfetch_target\" \
      pose: {position: {x: $T_X, y: $T_Y, z: $T_Z}}'" > "$out/target_spawn.txt" 2>&1 || { echo "target spawn failed"; exit 8; }
  dx "gz model -m skyfetch_target -p" >> "$out/target_spawn.txt" 2>&1 || true
  if quiet; then echo "target spawned (held-out: details hidden)"; else echo "target $TARGET (z $T_Z) spawned:"; tail -6 "$out/target_spawn.txt"; fi
  TARGET_ARGS="-p ask_class:=$T_CLS -p ask_color:=$T_COL -p target_class:=$T_CLS -p target_color:=$T_COL -p target_x:=$T_X -p target_y:=$T_Y"
fi
# S4b+ (user 2026-12-21): SCENARIO=<dev yaml> spawns every object of its first scenario with the gurdy3 models
# (sim/models/objects) and asks for its target; the target pose goes to the node only for the report
if [ -n "${SCENARIO:-}" ]; then
  python3 - "$SCENARIO" > "$out/objects.tsv" <<'PY'
import sys, yaml
sys.path.insert(0, ".")
from skyfetch_core.object_models import model_name
sc = yaml.safe_load(open(sys.argv[1]))["scenarios"][0]
objs = ([sc["target"]] if sc.get("target") else []) + list(sc.get("distractors") or [])
for o in objs:
    m = model_name(o["class"], o.get("color"))
    print(f"obj_{o['class']}_{o['color'] or 'none'}\t/home/ubuntu/skyfetch/sim/models/objects/{m}/model.sdf\t{o['x']}\t{o['y']}\t{o.get('yaw_deg', 0) * 3.141592653589793 / 180}")
man = sc.get("mannequin")
if man:                                     # the person (user 2026-12-22): named mannequin (people_gt picks it up)
    print(f"mannequin\t/home/ubuntu/skyfetch/sim/models/objects/mannequin/model.sdf\t{man['x']}\t{man['y']}\t{man.get('yaw_deg', 0) * 3.141592653589793 / 180}")
a, t = sc["ask"], sc.get("target")
args = f"-p ask_class:={a['class']} -p ask_color:={a.get('color') or 'none'}"   # null -> 'none' (rcl refuses an empty value)
if t:
    args += f" -p target_class:={t['class']} -p target_color:={t['color'] or 'none'} -p target_x:={t['x']} -p target_y:={t['y']}"
print("ARGS\t" + args)
PY
  cp "$SCENARIO" "$out/scenario.yaml"
  while IFS=$'\t' read -r n f x y yaw; do
    [ "$n" = ARGS ] && { TARGET_ARGS="$f"; continue; }
    dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
        --req 'sdf_filename: \"$f\" name: \"$n\" pose: {position: {x: $x, y: $y, z: 0}, orientation: {z: $(python3 -c "import math;print(math.sin($yaw/2))"), w: $(python3 -c "import math;print(math.cos($yaw/2))")}}'" \
        >> "$out/spawn_objects.txt" 2>&1 || { echo "spawn $n failed"; exit 8; }
  done < "$out/objects.tsv"
  sleep 2
  for n in $(grep -v '^ARGS' "$out/objects.tsv" | cut -f1); do echo "== $n"; dx "gz model -m $n -p" 2>&1 | grep -A2 Pose; done > "$out/object_poses.txt" || true
  if quiet; then echo "scenario: $(grep -vc '^ARGS' "$out/objects.tsv") objects spawned (held-out: details hidden)"
  else echo "scenario $SCENARIO: $(grep -vc '^ARGS' "$out/objects.tsv") objects spawned; $TARGET_ARGS"; fi
fi
# S5c drone phase (UGV_HOME=true, design.md §12.18): a static stand-in for the hexapod at home; the node keeps the uav_ugv
# distance from it and the never-monitor checks it
if [ "${UGV_HOME:-false}" = true ]; then
  dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
      --req 'sdf_filename: \"/home/ubuntu/skyfetch/sim/models/hexapod_proxy/model.sdf\" name: \"hexapod_proxy\" pose: {position: {x: 1.0, y: 3.0, z: 0}}'" \
      >> "$out/spawn_objects.txt" 2>&1 || { echo "spawn hexapod_proxy failed"; exit 8; }
  TARGET_ARGS="${TARGET_ARGS:-} -p ugv_at_home:=true"
fi
# flag demo_film (DEMO ONLY, README film): render-only follow camera (no visual / collision) + its bridge, recorder and
# cameraman; nothing the mission reads
if [ "${DEMO_FILM:-false}" = true ]; then
  dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
      --req 'sdf_filename: \"/home/ubuntu/skyfetch/sim/models/film_camera/model.sdf\" name: \"film_camera\" pose: {position: {x: 1.0, y: -0.4, z: 4.2}}'" \
      >> "$out/spawn_objects.txt" 2>&1 || { echo "spawn film_camera failed"; exit 8; }
  dxd "ros2 run ros_gz_bridge parameter_bridge /film/image@sensor_msgs/msg/Image[gz.msgs.Image /world/$WORLD/set_pose@ros_gz_interfaces/srv/SetEntityPose > $cin/bridge_film.log 2>&1"
  dxd "$WS && ros2 run skyfetch_uav film_recorder --ros-args -p out:=$cin/film > $cin/film_recorder.log 2>&1"
  dxd "$WS && ros2 run skyfetch_uav film_cameraman --ros-args -p world:=$WORLD -p odom_topic:=/uav/gt_odom -p start_x:=1.0 -p start_y:=1.0 > $cin/film_cameraman.log 2>&1"
  echo "demo_film: film camera spawned"
fi
DEMO_ARGS=""
[ "${DEMO_DET_FRAMES:-false}" = true ] && DEMO_ARGS="-p demo_detector_frames:=true -p demo_dir:=$cin/film_det"   # flag demo_detector_frames
dxd "$PIN_SIM ros2 run ros_gz_bridge parameter_bridge /world/$WORLD/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
     /uav/gt_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
     /skyfetch_lab/wall_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts \
     --ros-args -r /world/$WORLD/clock:=/clock > $cin/bridge.log 2>&1"
dxd "$WS && $PIN_SIM ros2 run skyfetch_uav ev_bridge > $cin/ev_bridge.log 2>&1"
EXPECT_PEOPLE=$(grep -c '^mannequin' "$out/objects.tsv" 2>/dev/null) || EXPECT_PEOPLE=0   # spawned people: the node waits for them
# people (flag people_input, user 2026-12-22): every model pose -> people_gt -> /skyfetch/people (ground truth)
dxd "$PIN_NODE ros2 run ros_gz_bridge parameter_bridge /world/$WORLD/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V /model/mannequin/pose_static@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V > $cin/bridge_pose.log 2>&1"
dxd "$WS && $PIN_NODE ros2 run skyfetch_uav people_gt --ros-args -p use_sim_time:=true > $cin/people_gt.log 2>&1"
dxd "gz topic -e -t /skyfetch_lab/wall_contacts > $cin/contacts.txt 2>&1"
dxd "mkdir -p /opt/px4/build/px4_sitl_default/rootfs && cd /opt/px4/build/px4_sitl_default/rootfs && \
     PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=$WORLD PX4_SIM_MODEL=gz_x500 PX4_GZ_MODEL_NAME=$UAV PX4_UXRCE_DDS_NS=uav \
     HEADLESS=1 $PARAMS $PIN_SIM ../bin/px4 -d > $cin/px4.log 2>&1"
dxd "$PIN_SIM MicroXRCEAgent udp4 -p 8888 > $cin/agent.log 2>&1"
for i in $(seq 120); do grep -q 'Startup script returned successfully' "$out/px4.log" 2>/dev/null && break; sleep 1; done
[ "$(stat -c %s "$out/px4.log")" -lt 5000000 ] || { echo "px4.log too big"; exit 5; }
# PX4_PARAM_* is applied BEFORE the airframe; a value equal to the compiled default is not marked as user-set, so the
# airframe's `param set-default` can replace it (4001_gz_x500 sets NAV_DLL_ACT 2: INC-2026-12-20-02). So every value is
# set again now and read back; any mismatch stops the run.
dx "cd /opt/px4/build/px4_sitl_default && python3 /home/ubuntu/skyfetch/scripts/s2_px4_params.py $cin/px4_params_effective.yaml --all" \
  > "$out/params.log" 2>&1 || { echo "param apply / read-back failed"; cat "$out/params.log"; exit 6; }
grep -c "^ok " "$out/params.log" | sed 's/^/params ok: /'
# readiness = commander's "Ready for takeoff!" (all arming checks pass). On failure, dump estimator + params + checks.
PXL="cd /opt/px4/build/px4_sitl_default && ./bin/px4-listener"
ready=0
for i in $(seq 90); do grep -q 'Ready for takeoff' "$out/px4.log" && { ready=1; break; }; sleep 1; done
dx "$PXL estimator_status_flags -n 1; $PXL vehicle_local_position -n 1; $PXL estimator_status -n 1" > "$out/estimator_at_ready.txt" 2>&1 || true
dx "cd /opt/px4/build/px4_sitl_default && for k in NAV_DLL_ACT COM_ARM_WO_GPS COM_OF_LOSS_T COM_DISARM_LAND COM_RC_IN_MODE; do ./bin/px4-param show \$k; done; ./bin/px4-commander check" > "$out/checks_at_ready.txt" 2>&1 || true
[ $ready = 1 ] || { echo "PX4 not ready for takeoff after 90 s (see estimator_at_ready.txt, checks_at_ready.txt)"; grep -E "Preflight Fail" "$out/px4.log" | sort | uniq -c | tail -6; exit 5; }
echo "PX4 ready for takeoff after $(( $(date +%s) - t0 )) s"
dx "cd /opt/px4/build/px4_sitl_default && for k in EKF2_EV_CTRL EKF2_HGT_REF EKF2_GPS_CTRL COM_ARM_WO_GPS MPC_XY_VEL_MAX COM_OBL_RC_ACT; do ./bin/px4-param show \$k | grep -E '^ *[x+* ]+ ' ; done" > "$out/params_readback.txt" 2>&1 || true

set +e
if [ "$MODE" = doorway ]; then
  dx "$WS && cd /home/ubuntu/skyfetch && timeout 1200 python3 scripts/s3_doorway.py $cin/doorway.json --timeout 1100" > "$out/run.log" 2>&1
  rc=$?
  tail -1 "$out/run.log"
else
  CAM_TOPICS=""
  [ $CAM = true ] && CAM_TOPICS="/uav/camera/image@sensor_msgs/msg/Image[gz.msgs.Image /uav/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image"
  dxd "$PIN_NODE ros2 run ros_gz_bridge parameter_bridge /uav/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan $CAM_TOPICS > $cin/bridge_scan.log 2>&1"
  # flag slam_mapping_only (INC-2026-12-20-12): overlay = no scan matching, no loop closure (pose from EV = simulator)
  SLAM_OVERLAY=""
  if [ "${SLAM_MAPPING_ONLY:-false}" = true ]; then
    SLAM_OVERLAY="--params-file /home/ubuntu/skyfetch/ros2_ws/src/skyfetch_bringup/config/uav_slam_mapping_only.yaml"
  fi
  echo "slam_mapping_only=${SLAM_MAPPING_ONLY:-false}" > "$out/slam_mode.txt"
  dxd "$PIN_NODE ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
       --params-file /home/ubuntu/skyfetch/ros2_ws/src/skyfetch_bringup/config/uav_slam_toolbox.yaml $SLAM_OVERLAY \
       -p use_sim_time:=true -p debug_logging:=${SLAM_DEBUG:-false} -r /map:=/uav/map -r /map_metadata:=/uav/map_metadata > $cin/slam.log 2>&1"
  # slam_toolbox (Jazzy) is a lifecycle node: started with `ros2 run` it stays unconfigured and never maps
  # (INC-2026-12-20-06); gurdy2 started it from a launch file that activates it
  # explore run 3 (attempt 1): `lifecycle get` saw the node but the next CLI call got "Node not found" (discovery race,
  # not confirmed) -> step through the states with retries, every answer logged, until active (max 60 s)
  slam_ok=0
  for i in $(seq 30); do
    s=$(dx "ros2 lifecycle get /slam_toolbox 2>&1" | tail -1); echo "$(date +%s) get: $s" >> "$out/slam_lifecycle.txt"
    case "$s" in
      active*) slam_ok=1; break ;;
      unconfigured*) dx "ros2 lifecycle set /slam_toolbox configure" >> "$out/slam_lifecycle.txt" 2>&1 || true ;;
      inactive*) dx "ros2 lifecycle set /slam_toolbox activate" >> "$out/slam_lifecycle.txt" 2>&1 || true ;;
    esac
    sleep 2
  done
  [ $slam_ok = 1 ] || { echo "slam_toolbox activation failed"; cat "$out/slam_lifecycle.txt"; exit 6; }
  # read back what slam_toolbox really uses; with slam_mapping_only both must be False, else do not fly
  for p in use_scan_matching do_loop_closing; do
    echo "$p: $(dx "ros2 param get /slam_toolbox $p 2>&1" | tail -1)" >> "$out/slam_mode.txt"
  done
  cat "$out/slam_mode.txt"
  if [ "${SLAM_MAPPING_ONLY:-false}" = true ] && [ "$(grep -c 'Boolean value is: False' "$out/slam_mode.txt")" != 2 ]; then
    echo "slam_mapping_only requested but slam_toolbox does not report both off: not flying"; exit 7
  fi
  # proof of the CPU split (flag sim_cpu_pinning): every process's allowed CPUs, 40 s into the run
  dxd "sleep 40; for p in \$(pgrep -f 'gz sim|bin/px4|MicroXRCEAgent|ev_bridge|mission_node|slam_toolbox'); do \
       echo \"\$(taskset -cp \$p 2>/dev/null) \$(tr '\\0' ' ' < /proc/\$p/cmdline | cut -c1-60)\"; done > $cin/affinity.txt 2>&1"
  dx "$WS && cd /home/ubuntu/skyfetch && timeout 3500 $PIN_NODE ros2 run skyfetch_uav mission_node --ros-args -p out:=$cin/explore.json \
     -p door_align_crossing:=${DOOR_ALIGN:-false} -p surface_clearance_planning:=${SURFACE_CLEAR:-false} -p door_passage_edges:=${DOOR_EDGES:-false} \
     -p yolo_detector:=${YOLO:-false} -p low_obstacle_layer:=${LOW_OBST:-false} \
     -p vision_heading_detections:=${VISION_HEADING:-false} -p yaw_rate_cap:=${YAW_CAP:-false} \
     -p detector_low_priority:=${DET_LOWPRIO:-false} -p detector_stop_on_return:=${DET_STOP_RETURN:-false} \
     -p explore_until_hexapod_path:=${UNTIL_HEX_PATH:-false} -p keepout_exact_check:=${KEEPOUT_EXACT:-false} -p people_input:=${PEOPLE_INPUT:-false} -p landing_rate_guard:=${LAND_GUARD:-false} -p expect_people:=$EXPECT_PEOPLE \
     -p diag_skip_inference:=${DIAG_SKIP_INFER:-false} $(for f in ${DRONE_FLAGS:-}; do printf -- '-p %s:=true ' $f; done) \
     ${DEV_WALL_TIMEOUT_S:+-p wall_timeout_s:=$DEV_WALL_TIMEOUT_S} ${DEV_EXPLORE_MAX_S:+-p dev_explore_max_s:=$DEV_EXPLORE_MAX_S} $TARGET_ARGS $DEMO_ARGS" \
    > "$out/run.log" 2>&1
  rc=$?
  if quiet; then echo "RESULT written to explore.json (held-out: not printed)"; else grep -a "RESULT" "$out/run.log" | tail -1 | cut -c1-3000; fi
fi
# PX4 end state (land detector inputs: explore run 1 never detected a floor landing) + the flight log (ulog)
PXE="cd /opt/px4/build/px4_sitl_default && for tp in vehicle_land_detected hover_thrust_estimate vehicle_thrust_setpoint \
     vehicle_torque_setpoint actuator_motors control_allocator_status vehicle_local_position vehicle_attitude \
     trajectory_setpoint vehicle_control_mode vehicle_status; do echo TOPIC: \$tp; ./bin/px4-listener \$tp -n 1; done"
dx "$PXE" > "$out/px4_end_state.txt" 2>&1 || true
dx "mkdir -p $cin/ulog && cp -r /opt/px4/build/px4_sitl_default/rootfs/log/. $cin/ulog/ && chown -R \$(stat -c %u:%g $cin) $cin/ulog" \
  > "$out/ulog_copy.txt" 2>&1 || true
# positive control for the contact sensors: a 0.2 m box spawned overlapping the west wall (x -0.1..0) at y 2.0 must
# produce contact messages; otherwise "0 contacts" in the flight proves nothing
n0=$(grep -cE 'name: "skyfetch_lab_walls::(wall|lintel)_[0-9]+::' "$out/contacts.txt" 2>/dev/null || true)
dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
    --req 'sdf_filename: \"/home/ubuntu/skyfetch/sim/models/contact_probe/model.sdf\" name: \"contact_probe\" \
    pose: {position: {x: 0.05, y: 2.0, z: 0.5}}'" \
  > "$out/contact_probe_spawn.txt" 2>&1 || true
sleep 4
n1=$(grep -cE 'name: "skyfetch_lab_walls::(wall|lintel)_[0-9]+::' "$out/contacts.txt" 2>/dev/null || true)
echo "contact_probe: wall-collision lines before=${n0:-0} after=${n1:-0} (positive control: after > before)" | tee "$out/contact_probe.txt"

# PX4's received offboard stream: max setpoint gap per run (user 2026-12-21; COM_OF_LOSS_T 1.0 s)
dx "cd /home/ubuntu/skyfetch && for f in $cin/ulog/*/*.ulg; do python3 scripts/ulog_gaps.py \$f; done" > "$out/setpoint_gaps.json" 2>&1 || true
set -e
dx "gz model -m $UAV -p" > "$out/gz_pose_end.txt" 2>&1 || true
if [ -n "${SCENARIO:-}" ]; then                 # S5c: the world state at the end of the drone phase (carried into phase 2)
  for n in $(grep -v '^ARGS' "$out/objects.tsv" | cut -f1); do echo "== $n"; dx "gz model -m $n -p" 2>&1 | grep -A2 Pose; done \
    > "$out/object_poses_end.txt" || true
fi
ncontact=$(grep -cE 'name: "skyfetch_lab_walls::(wall|lintel)_[0-9]+::' "$out/contacts.txt" 2>/dev/null || true)
[ -f "$out/contact_probe.txt" ] && ncontact="${n0:-0} during the flight; probe: $(cat "$out/contact_probe.txt")"
{
  echo "mode=$MODE rc=$rc wall_s=$(( $(date +%s) - t0 ))"
  echo "wall_contact_lines=${ncontact:-0}"
  echo "max_setpoint_gap: $(python3 -c "import json,sys; d=json.loads(open(sys.argv[1]).read().strip().splitlines()[-1]); s=d['trajectory_setpoint']; o=d['offboard_control_mode']; print(f'IN OFFBOARD: trajectory_setpoint {s[\"in_offboard\"][\"max_gap_s\"]} s at {s[\"in_offboard\"][\"at_s\"]} ({s[\"in_offboard\"][\"gaps_over_0.3\"]} > 0.3 s), offboard_control_mode {o[\"in_offboard\"][\"max_gap_s\"]} s ({o[\"in_offboard\"][\"gaps_over_0.3\"]} > 0.3 s); whole log {s[\"max_gap_s\"]} s')" "$out/setpoint_gaps.json" 2>/dev/null || echo n/a)"
  scripts/host_summary.sh "$out/host.tsv"   # host_summary
  echo "wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv")"
  echo "wsl_avail_min_mb=$(awk 'NR>1{if(m==""||$3<m)m=$3}END{print m}' "$out/ram.tsv")"
  echo "container_peak_mib=$(awk 'NR>1 && $4!="-"{gsub("MiB","",$4); if($4+0>m)m=$4+0}END{print m}' "$out/ram.tsv")"
  echo "gpu_mem_used_peak_mib=$(awk -F', ' '{if($2>m)m=$2}END{print m}' "$out/gpu.csv") (whole GPU)"
  echo "process_rss_peak_mb:"; awk -F'\t' '{if($3>m[$2])m[$2]=$3}END{for(k in m)printf "  %s %d\n", k, m[k]/1024}' "$out/procs.tsv" | sort -k2 -rn | head -8
} | tee "$out/summary.txt"
# per-run detection / FOUND / chair / setpoint-gap report for scenario runs (user 2026-12-21)
if [ -n "${SCENARIO:-}" ] && [ -f "$out/explore.json" ]; then
  PY=python3; [ -x .venv/bin/python ] && PY=.venv/bin/python
  $PY -m skyfetch_core.s4b_report "$out" > "$out/run_report.json" 2>&1 || true
  cat "$out/run_report.json"
fi
exit $rc
