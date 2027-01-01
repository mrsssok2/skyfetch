#!/usr/bin/env bash
# S5c full fetch chain, phase split (design.md §12.18; flags ugv_fetch_chain + ugv_door_crossing forced on for the run):
#   1. drone phase  = scripts/s3_run.sh explore at 4 ms with the six S4 flags + UGV_HOME (hexapod stand-in at home)
#   2. hexapod phase = scripts/s5c_hexapod.sh at 1 ms, only if the drone reported FOUND and no safety stop
#   3. report        = python -m skyfetch_core.s5c_report (scored from Gazebo ground truth, brief §6)
# The shared lock is held for BOTH phases (the inner scripts see GPU_LOCK_OWNER_PID and do not re-acquire).
#   scripts/s5c_chain.sh SCENARIO_ID [DEV_YAML]       -> results/s5c/<id>_<ts>/{drone,hexapod,chain_report.json}
#   DRONE_ONLY=true: stop after the drone phase (its run_report.json)
#   DEMO_FILM=true DEMO_DET_FRAMES=true (flags demo_film / demo_detector_frames, DEMO ONLY): film frames in drone/film,
#   hexapod/film, detector frames in drone/film_det (README film, tools/demo_film)
#   CHAIN_YOLO=false CHAIN_LOW_OBST=false: camera off (geometric target camera, S3 style; diagnostic run C)
#   Forced on since 2026-12-21 (user; held-out procedure design.md §12.20): detector_stop_on_return (drone),
#   ugv_wrist_yaw + held_check_per_class (hexapod); 2026-12-22 (user, after d5): explore_until_hexapod_path (drone),
#   ugv_unknown_blocked + ugv_lidar_stop_guard (hexapod). CHAIN_DET_STOP_RETURN / CHAIN_WRIST_YAW / CHAIN_HELD_PER_CLASS=false
#   only for diagnostics.
set -euo pipefail
cd "$(dirname "$0")/.."
SID=${1:?scenario id}; DEV=${2:-tests/dev/s5c_dev_v1.yaml}
# HELDOUT=true (user 2026-12-22): freeze check first; the whole run's output goes to a file in its result dir; stdout
# shows only skyfetch_core.heldout_print's line (id, run, PASS/FAIL, codes, scored metrics; never the scenario)
if [ "${HELDOUT:-false}" = true ] && [ -z "${_HELDOUT_INNER:-}" ]; then
  PYH=python3; [ -x .venv/bin/python ] && PYH=.venv/bin/python
  $PYH scripts/s7_freeze.py check > /dev/null 2>&1 || { echo "$SID run${HELDOUT_RUN:-?} REFUSED freeze check failed (scripts/s7_freeze.py check)"; exit 2; }
  mark=$(date +%s); tmp=$(mktemp -p results .heldout_XXXXXX.log)
  set +e; _HELDOUT_INNER=1 "$0" "$@" > "$tmp" 2>&1; rc=$?; set -e
  d=$(ls -td results/s5c/${SID}_* 2>/dev/null | head -1)
  if [ -n "$d" ] && [ "$(stat -c %Y "$d")" -ge "$mark" ]; then
    mv "$tmp" "$d/chain_stdout.log"
    $PYH -m skyfetch_core.heldout_print "$SID" "${HELDOUT_RUN:-0}" "$d/chain_report.json"
  else
    echo "$SID run${HELDOUT_RUN:-0} FAIL reported=NO_REPORT"
  fi
  exit $rc
fi
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s5c_$SID" || exit 1
out=results/s5c/${SID}_$(date +%Y%m%dT%H%M%S); mkdir -p "$out"
python3 - "$DEV" "$SID" > "$out/scenario.yaml" <<'PY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
sc = [s for s in d["scenarios"] if s["id"] == sys.argv[2]]
assert sc, "no such scenario"
yaml.safe_dump({"suite": d["suite"], "world": d["world"], "scenarios": sc}, sys.stdout, sort_keys=False)
PY
t0=$(date +%s)
set +e
OUT=$out/drone SCENARIO=$out/scenario.yaml YOLO=${CHAIN_YOLO:-true} LOW_OBST=${CHAIN_LOW_OBST:-true} DOOR_ALIGN=true SURFACE_CLEAR=true DOOR_EDGES=true \
  SLAM_MAPPING_ONLY=true UGV_HOME=true VISION_HEADING=true YAW_CAP=true DET_STOP_RETURN=${CHAIN_DET_STOP_RETURN:-true} \
  DRONE_FLAGS=${CHAIN_DRONE_FLAGS-"confirm_class_vote abort_lands search_blocked_reason explore_stall_blacklist"} \
  SIM_CPU_PINNING=${CHAIN_CPU_PINNING:-false} SLOW_LANDING=${CHAIN_SLOW_LANDING:-true} LAND_GUARD=${CHAIN_LAND_GUARD:-true} UNTIL_HEX_PATH=${CHAIN_UNTIL_HEX_PATH:-true} KEEPOUT_EXACT=${CHAIN_KEEPOUT_EXACT:-true} PEOPLE_INPUT=${CHAIN_PEOPLE_INPUT:-true} \
  DEMO_FILM=${DEMO_FILM:-false} DEMO_DET_FRAMES=${DEMO_DET_FRAMES:-false} \
  scripts/s3_run.sh explore > "$out/drone.log" 2>&1
rc1=$?
set -e
echo "drone phase rc=$rc1 wall_s=$(( $(date +%s) - t0 ))"; tail -15 "$out/drone.log" | cut -c1-400
PY=python3; [ -x .venv/bin/python ] && PY=.venv/bin/python
if [ "${DRONE_ONLY:-false}" = true ]; then           # re-measure the drone phase only (user 2026-12-21)
  echo "DRONE_ONLY: hexapod phase NOT run"; exit $rc1
fi
HEX_TIMEOUT_S=${HEX_TIMEOUT_S:-3300}   # outer backstop (the program's own watchdog trips at 45 min)
go=$($PY - "$out/drone/explore.json" <<'PY'
import json, sys
try:
    j = json.load(open(sys.argv[1]))
except Exception as e:
    print(f"stop: no drone result ({e!r})"); sys.exit()
pe = j.get("px4_end") or {}
if j.get("safety_stop"):
    print(f"stop: SAFETY {j['safety_stop']}")
elif j.get("never"):
    print(f"stop: SAFETY never-events {j['never']}")
elif j.get("result") != "FOUND":
    print(f"no hexapod phase: drone result {j.get('result')}")
elif not pe.get("landed") or pe.get("armed"):
    print(f"no hexapod phase: drone not landed + disarmed {pe}")
else:
    print("go")
PY
)
echo "$go"
rc2=0
if [ "$go" = go ]; then
  t1=$(date +%s)
  set +e
  UGV_DOOR_CROSSING=true UGV_WRIST_YAW=${CHAIN_WRIST_YAW:-true} HELD_PER_CLASS=${CHAIN_HELD_PER_CLASS:-true} \
    UGV_UNKNOWN_BLOCKED=${CHAIN_UNKNOWN_BLOCKED:-true} UGV_LIDAR_GUARD=${CHAIN_LIDAR_GUARD:-true} PEOPLE_INPUT=${CHAIN_PEOPLE_INPUT:-true} \
    CARRY_SMOOTH=${CHAIN_CARRY_SMOOTH:-false} HELD_FINGERS_FIRST=${CHAIN_HELD_FINGERS_FIRST:-true} \
    WRIST_YAW_SQUARE=${CHAIN_WRIST_YAW_SQUARE:-true} GRIP_REGRASP=${CHAIN_GRIP_REGRASP:-true} \
    HANDOFF_OWN_POSITION=${CHAIN_HANDOFF_OWN_POSITION:-true} PUT_DOWN_SETTLE=${CHAIN_PUT_DOWN_SETTLE:-false} \
    DEMO_FILM=${DEMO_FILM:-false} timeout $HEX_TIMEOUT_S scripts/s5c_hexapod.sh "$out/drone" "$out/hexapod" > "$out/hexapod.log" 2>&1
  rc2=$?
  if [ ! -s "$out/hexapod/hexapod.json" ]; then            # reliability pass: the run always ends with a result
    mkdir -p "$out/hexapod"
    python3 - "$out/hexapod/hexapod.json" "$rc2" <<'PYT'
import json, sys
rc = sys.argv[2]                       # INC-2026-12-23-02: label by the real cause ("124" = the outer timeout fired)
res = "FAILED_TIMEOUT" if rc == "124" else "FAILED_CRASH"
json.dump({"chain": {"result": res, "why": f"hexapod phase ended without a result (rc {rc})",
                     "phases": [], "events": []}}, open(sys.argv[1], "w"), indent=1)
PYT
  fi
  set -e
  echo "hexapod phase rc=$rc2 wall_s=$(( $(date +%s) - t1 ))"; tail -8 "$out/hexapod.log" | cut -c1-1500
fi
$PY -m skyfetch_core.s5c_report "$out" > "$out/chain_report.json" 2>&1 || true
cat "$out/chain_report.json"
case "$go" in stop:*) exit 9 ;; esac
exit $(( rc1 != 0 ? rc1 : rc2 ))
