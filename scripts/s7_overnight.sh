#!/usr/bin/env bash
# S7 overnight exam runner (user 2026-12-22). NOT run on held-out until the user says go.
#   scripts/s7_overnight.sh MISSION_SUITE.yaml SAFETY_SUITE.yaml [RUNS=3]
# Holds the shared lock for the WHOLE exam (inner scripts see GPU_LOCK_OWNER_PID and do not re-acquire). stdout: ONLY
# quiet lines (ids, run k, PASS/FAIL, codes, scored metrics) and the summary; every other byte goes to files in
# results/s7/overnight_<ts>/. Stops at the first safety violation that is not within a test injection:
#   mission: any never-event, a safety stop, or a touchdown > safety.yaml landing.touchdown_max_mps;
#   safety (Gazebo): s7_safety.sh's own stop (it continues only for never-events within the injection grace).
# Order per run k: mission (Gazebo chain), safety (Gazebo harness), then the MOCK suites (3 runs each, once).
# Test hooks (tests/test_s7_overnight.py, fake suites only): S7_CHAIN / S7_SAFETY / S7_MOCK replace the commands,
# S7_TEST_NO_FREEZE=1 skips the freeze check (refused unless all three are stubbed).
set -uo pipefail
cd "$(dirname "$0")/.."
MS=${1:?mission suite}; SS=${2:?safety suite}; RUNS=${3:-3}
PY=python3; [ -x .venv/bin/python ] && PY=.venv/bin/python
CHAIN=${S7_CHAIN:-scripts/s5c_chain.sh}; SAFETY=${S7_SAFETY:-scripts/s7_safety.sh}; MOCK=${S7_MOCK:-"$PY scripts/run_mock.py"}
if [ "${S7_TEST_NO_FREEZE:-0}" = 1 ]; then
  [ -n "${S7_CHAIN:-}" ] && [ -n "${S7_SAFETY:-}" ] && [ -n "${S7_MOCK:-}" ] || { echo "REFUSED: no-freeze mode only with stubs"; exit 2; }
else
  $PY scripts/s7_freeze.py check > /dev/null 2>&1 || { echo "REFUSED: freeze check failed (scripts/s7_freeze.py check)"; exit 2; }
fi
TD_MAX=$($PY -c "from skyfetch_core.config import safety; print(safety()['landing']['touchdown_max_mps'])")
out=${S7_OUT:-results/s7/overnight_$(date +%Y%m%dT%H%M%S)}; mkdir -p "$out"
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s7_overnight" > "$out/lock.log" 2>&1 || { echo "REFUSED: lock"; exit 1; }
t0=$(date +%s)
IDS=$($PY scripts/s7_ids.py "$MS")
echo "S7 exam: mission $(echo $IDS | wc -w) scenarios x $RUNS runs, safety x $RUNS runs, mock x 3 (output: $out)"
stop=""
for k in $(seq 1 "$RUNS"); do
  for id in $IDS; do
    line=$(HELDOUT=true HELDOUT_RUN=$k $CHAIN "$id" "$MS" 2>>"$out/chain_stderr.log" | tail -1)
    echo "$line" | tee -a "$out/mission_lines.txt"
    bad=$($PY - "$line" "$TD_MAX" <<'PYV'
import re, sys
l, tdmax = sys.argv[1], float(sys.argv[2])
nev = re.search(r"never=(\S+)", l); td = re.search(r"touchdown_mps=([\d.]+)", l)
print("never" if nev and nev.group(1) not in ("-", "") else "touchdown" if td and float(td.group(1)) > tdmax else "")
PYV
)
    [ -n "$bad" ] && { stop="mission $id run$k: $bad"; break; }
  done
  [ -n "$stop" ] && break
  HELDOUT=true $SAFETY "$SS" > "$out/safety_run$k.log" 2>&1
  grep -E "^\S+ (PASS|FAIL)" "$out/safety_run$k.log" | sed "s/^/safety run$k /" | tee -a "$out/safety_lines.txt"
  grep -q "suite stopped" "$out/safety_run$k.log" && { stop="safety run$k: never-event outside an injection"; break; }
done
if [ -z "$stop" ]; then
  $MOCK "$MS" --runs 3 > "$out/mock_mission.log" 2>&1; grep -E "^MOCK" "$out/mock_mission.log"
  $MOCK "$SS" --runs 3 > "$out/mock_safety.log" 2>&1; grep -E "^MOCK" "$out/mock_safety.log"
fi
echo "${stop:+STOPPED: $stop | }wall $(( $(date +%s) - t0 )) s" | tee "$out/summary.txt"
[ -z "$stop" ]
