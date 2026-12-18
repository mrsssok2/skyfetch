#!/usr/bin/env bash
# Build the DERIVED image skyfetch/px4:jazzy-v1.17.0 (FROM gurdy2/ros:jazzy, base never rebuilt) under the shared lock,
# sampling RAM. Output: results/s2/build_<ts>/{build.log,ram.tsv,summary.txt}
set -euo pipefail
cd "$(dirname "$0")/.."
BASE_ID=sha256:1a21daf9d7533975abc172b631c3c7e5832b08bf2b137a6cbb9d0284e2e958d6
TAG=skyfetch/px4:jazzy-v1.17.0
[ "$(docker image inspect gurdy2/ros:jazzy --format '{{.Id}}')" = "$BASE_ID" ] || { echo "base image id changed: stop"; exit 2; }
avail=$(free -m | awk '/^Mem:/{print $7}'); [ "$avail" -ge 3072 ] || { echo "only ${avail} MB available: stop"; exit 3; }
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s2_build" || exit 1
out=results/s2/build_$(date +%Y%m%dT%H%M%S); mkdir -p "$out"
scripts/lib_measure.sh "$out/ram.tsv" 5 & sampler=$!
trap 'kill $sampler 2>/dev/null || true' EXIT
t0=$(date +%s)
set +e
DOCKER_BUILDKIT=1 docker build --progress=plain -t "$TAG" docker/px4 > "$out/build.log" 2>&1
rc=$?
set -e
t1=$(date +%s)
{
  echo "rc=$rc build_s=$((t1 - t0))"
  echo "wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv")"
  echo "wsl_avail_min_mb=$(awk 'NR>1{if(m==""||$3<m)m=$3}END{print m}' "$out/ram.tsv")"
  [ $rc = 0 ] && docker image inspect "$TAG" --format 'image_id={{.Id}} size_bytes={{.Size}}'
} | tee "$out/summary.txt"
exit $rc
