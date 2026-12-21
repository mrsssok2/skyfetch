#!/usr/bin/env bash
# Host log for every Gazebo run (user 2026-12-21 after the d2 freeze): one TSV row every PERIOD s (default 5) until
# killed (by exact PID, by the run script that started it). Read-only: /proc, nvidia-smi, docker ps, the lock info.
# Columns:
#   wall_unix  uptime_s  load1  cpu_busy_pct  iowait_pct  mem_avail_mb  swap_used_mb  gpu_util_pct  gpu_mem_mb
#   gpu_temp_c  gpu_pstate  lock_owner  containers (name:image;...)  gap_s (wall time since the previous row; a gap
#   >> PERIOD = this VM did not run: laptop sleep / WSL pause)  uptime_gap_s (same from /proc/uptime)
# Usage: scripts/host_monitor.sh OUT.tsv [PERIOD]
set -u
out=$1; period=${2:-5}
smi=/usr/lib/wsl/lib/nvidia-smi; command -v nvidia-smi >/dev/null && smi=nvidia-smi
printf 'wall_unix\tuptime_s\tload1\tcpu_busy_pct\tiowait_pct\tmem_avail_mb\tswap_used_mb\tgpu_util_pct\tgpu_mem_mb\tgpu_temp_c\tgpu_pstate\tlock_owner\tcontainers\tgap_s\tuptime_gap_s\n' > "$out"
read -r _ u0 n0 s0 i0 w0 q0 sq0 st0 _ < /proc/stat
pw=""; pu=""
while true; do
  now=$(date +%s.%N | cut -c1-14); up=$(cut -d' ' -f1 /proc/uptime); load=$(cut -d' ' -f1 /proc/loadavg)
  read -r _ u n s i w q sq st _ < /proc/stat
  tot=$(( (u+n+s+i+w+q+sq+st) - (u0+n0+s0+i0+w0+q0+sq0+st0) )); idle=$(( (i+w) - (i0+w0) )); iow=$(( w - w0 ))
  busy=$(awk -v t=$tot -v d=$idle 'BEGIN{printf "%.1f", (t>0) ? 100*(t-d)/t : 0}')
  iop=$(awk -v t=$tot -v d=$iow 'BEGIN{printf "%.1f", (t>0) ? 100*d/t : 0}')
  u0=$u; n0=$n; s0=$s; i0=$i; w0=$w; q0=$q; sq0=$sq; st0=$st
  ma=$(awk '/MemAvailable/{printf "%d", $2/1024}' /proc/meminfo)
  sw=$(awk '/SwapTotal/{t=$2} /SwapFree/{f=$2} END{printf "%d", (t-f)/1024}' /proc/meminfo)
  g=$(timeout 3 $smi --query-gpu=utilization.gpu,memory.used,temperature.gpu,pstate --format=csv,noheader,nounits 2>/dev/null | head -1 | tr -d ' ' | tr ',' '\t')
  [ -n "$g" ] || g=$'NA\tNA\tNA\tNA'
  lk=$(grep -o '^owner=.*' "$HOME/projects/.gpu_lock.info" 2>/dev/null | cut -d= -f2); [ -n "$lk" ] || lk=none
  ct=$(timeout 5 docker ps --format '{{.Names}}:{{.Image}}' 2>/dev/null | tr '\n' ';'); [ -n "$ct" ] || ct=none
  gap=NA; ugap=NA
  [ -n "$pw" ] && gap=$(awk -v a=$now -v b=$pw 'BEGIN{printf "%.1f", a-b}')
  [ -n "$pu" ] && ugap=$(awk -v a=$up -v b=$pu 'BEGIN{printf "%.1f", a-b}')
  pw=$now; pu=$up
  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$now" "$up" "$load" "$busy" "$iop" "$ma" "$sw" "$g" "$lk" "$ct" "$gap" "$ugap" >> "$out"
  sleep "$period"
done
