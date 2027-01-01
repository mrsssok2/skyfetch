#!/usr/bin/env bash
# ON THE RENTED BOX, after box_setup.sh. DEV scenario d1_can only (tests/dev/s5c_dev_v1.yaml), never held-out.
#   box_run.sh smoke   drone phase only, exploration capped at 20 s: PX4, detector frames, film camera, landing
#   box_run.sh film    the full d1 chain with the film on; at most ONE retry if it does not end FETCHED (every try
#                      is kept and listed); then tools/demo_film/edit.py on the first FETCHED try
# Everything lands in /workspace/out (the laptop downloads it). Exit file /workspace/out/<mode>.exit.
set -uo pipefail
MODE=${1:?smoke|film}
W=/workspace; R=$W/skyfetch; O=$W/out; mkdir -p $O
cd $R
export BOX_NATIVE=true DEMO_FILM=true DEMO_DET_FRAMES=true GPU_LOCK=$W/.gpu_lock HOME=/root
say() { echo "SKYFETCH $(date -u +%T) $MODE: $*" | tee -a $O/$MODE.log; }
last_run() { ls -td results/s5c/d1_can_* 2>/dev/null | head -1; }
count() { ls "$1" 2>/dev/null | wc -l; }
rc=1
if [ "$MODE" = smoke ]; then
  DRONE_ONLY=true DEV_EXPLORE_MAX_S=20.0 scripts/s5c_chain.sh d1_can tests/dev/s5c_dev_v1.yaml > $O/smoke_chain.log 2>&1
  d=$(last_run)
  say "run $d: film frames $(count $d/drone/film), detector frames $(count $d/drone/film_det), $(grep -m1 -o 'set_pose #1 success=[A-Za-z]*' $d/drone/film_cameraman.log)"
  say "drone: $(python3 -c "import json,sys; j=json.load(open(sys.argv[1])); print(j.get('result'), j.get('why'), 'landed', (j.get('px4_end') or {}).get('landed'), 'rtf', j.get('rtf'))" $d/drone/explore.json 2>&1 | cut -c1-300)"
  tail -25 $d/drone/summary.txt >> $O/smoke.log 2>/dev/null
  [ "$(count $d/drone/film)" -gt 10 ] && [ "$(count $d/drone/film_det)" -gt 2 ] && rc=0
  # camera moved: first vs last film frame must differ (the cameraman followed the drone)
  tar -czf $O/smoke_run.tgz --exclude='*/film/*' --exclude='*/film_det/*' --exclude='contacts.txt' "$d" 2>/dev/null
  ls $d/drone/film | sed -n '1p;$p' | while read -r f; do cp "$d/drone/film/$f" $O/smoke_$f; done
  # early check (user 2027-01-01): the hexapod phase's RTF with the film camera on, from a handoff of the laptop's
  # earlier d1 drone phase (results/s5c/d1_can_20261223T061720/drone, uploaded as /workspace/up/probe); 420 s wall,
  # then stopped. A probe only: never reported as a mission result.
  if [ "$(count $d/drone/film)" -eq 0 ]; then say "no drone film frames: hexapod probe skipped"; echo 1 > $O/$MODE.exit; exit 1; fi
  P=results/s5c/probe_hexapod_$(date +%Y%m%dT%H%M%S); mkdir -p $P/drone; cp /workspace/up/probe/* $P/drone/
  UGV_DOOR_CROSSING=true UGV_WRIST_YAW=true HELD_PER_CLASS=true UGV_UNKNOWN_BLOCKED=true UGV_LIDAR_GUARD=true PEOPLE_INPUT=true \
    HELD_FINGERS_FIRST=true WRIST_YAW_SQUARE=true GRIP_REGRASP=true HANDOFF_OWN_POSITION=true \
    timeout 420 scripts/s5c_hexapod.sh $P/drone $P/hexapod > $O/probe_hexapod.log 2>&1
  say "hexapod probe rc=$? film frames $(count $P/hexapod/film)"
  ( source scripts/lib_native.sh; NATIVE_PGIDS=$P/hexapod/native_pgids.txt; native_cleanup )   # its own groups only
  python3 tools/demo_film/project.py $d/drone $P/hexapod > $O/projection.json 2>> $O/smoke.log
  say "projection: $(cat $O/projection.json)"
  python3 -c "import json,sys; j=json.load(open(sys.argv[1])); sys.exit(0 if j.get('try_wall_s') else 1)" $O/projection.json || rc=1
elif [ "$MODE" = film ]; then
  good=""
  for try in 1 2; do
    t0=$(date +%s)
    scripts/s5c_chain.sh d1_can tests/dev/s5c_dev_v1.yaml > $O/film_try${try}_chain.log 2>&1
    d=$(last_run)
    # chain_report.json says the outcome in "reported" (box 69383115: reading "result" gave None, both FETCHED tries
    # were judged not FETCHED and the edit was skipped)
    res=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('reported'))" $d/chain_report.json 2>/dev/null)
    say "try $try: $d result=$res wall_s=$(( $(date +%s) - t0 )) film frames drone $(count $d/drone/film) hexapod $(count $d/hexapod/film)"
    tar -czf $O/film_try${try}_run.tgz --exclude='*/film/*' --exclude='*/film_det/*' --exclude='contacts.txt' "$d" 2>/dev/null
    if [ "$res" = FETCHED ]; then good=$d; break; fi
  done
  if [ -n "$good" ]; then
    python3 tools/demo_film/edit.py "$good" $O/film >> $O/film.log 2>&1 && rc=0
    say "edit rc=$rc: $(ls $O/film 2>/dev/null | tr '\n' ' ')"
  else
    say "no FETCHED try: no film"
  fi
fi
echo $rc > $O/$MODE.exit
exit $rc
