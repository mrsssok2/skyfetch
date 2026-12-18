#!/usr/bin/env bash
# RAM sampler: every $2 s append "epoch wsl_used_mb wsl_avail_mb container_mem" to $1 until killed.
#   scripts/lib_measure.sh OUT.tsv [PERIOD_S] [CONTAINER_NAME]
out=$1; period=${2:-2}; cname=${3:-}
echo -e "epoch\twsl_used_mb\twsl_avail_mb\tcontainer_mem" > "$out"
while true; do
  read -r used avail < <(free -m | awk '/^Mem:/{print $3, $7}')
  cm="-"
  [ -n "$cname" ] && cm=$(docker stats --no-stream --format '{{.MemUsage}}' "$cname" 2>/dev/null | awk '{print $1}')
  echo -e "$(date +%s)\t$used\t$avail\t${cm:--}" >> "$out"
  sleep "$period"
done
