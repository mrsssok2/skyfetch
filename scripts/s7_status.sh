#!/usr/bin/env bash
# Liveness of a running S7 exam WITHOUT reading any case log (INC-2026-12-23-07): prints only the newest case id,
# its phase (drone / hexapod, from which result folders exist), its age, the runner's last score line id, and RAM.
cd "$(dirname "$0")/.."
log=$(ls -t results/s7/overnight_*.log 2>/dev/null | head -1)
[ -n "$log" ] || { echo "no overnight log"; exit 0; }
echo "runner: $log ($(grep -c ' run[0-9] ' "$log") score lines; last: $(tail -1 "$log" | awk '{print $1, $2, $3}'))"
d=$(ls -td results/s5c/m[0-9]*_* 2>/dev/null | head -1)
if [ -n "$d" ]; then
  ph=drone; [ -d "$d/hexapod" ] && ph=hexapod; [ -f "$d/chain_report.json" ] && ph=done
  echo "newest case: $(basename "$d" | cut -d_ -f1) phase=$ph age_s=$(( $(date +%s) - $(stat -c %Y "$d") ))"
fi
echo "containers: $(docker ps --format '{{.Names}}' | tr '\n' ' ')"
free -m | awk 'NR==2 {print "wsl_used_mb=" $3 " avail_mb=" $7}'
