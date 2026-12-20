#!/usr/bin/env bash
# Proves the skyfetch_lab wall contact sensors work before a flight relies on "no contact" (user 2026-12-20).
# gz only (no PX4), one container, under the shared lock. Two probes (sim/models/contact_probe, 0.2 m box):
#   negative control: dropped on open floor in room A (2, 2)   -> must give 0 wall-contact messages
#   positive control: spawned overlapping the west wall (x 0.05) -> must give messages naming a wall collision
# Output: results/s3/contact_probe_<ts>/ (contacts_*.txt, ram.tsv, summary.txt). Exit 0 only if both controls pass.
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE=skyfetch/px4:jazzy-v1.17.0
NAME=skyfetch_s3probe_$$
WORLD=skyfetch_lab
TOPIC=/skyfetch_lab/wall_contacts
source scripts/gpu_lock.sh && gpu_lock_acquire "skyfetch:s3_contact_probe" || exit 1
out=results/s3/contact_probe_$(date +%Y%m%dT%H%M%S); mkdir -p "$out"; cin=/home/ubuntu/skyfetch/$out
cleanup() { kill "${sampler:-}" 2>/dev/null || true; docker logs "$NAME" > "$out/container.log" 2>&1 || true
            docker stop -t 5 "$NAME" > /dev/null 2>&1 || true; docker rm "$NAME" > /dev/null 2>&1 || true; }
trap cleanup EXIT
docker run -d --name "$NAME" --init --memory 4g --network none -e GZ_PARTITION=skyfetch_probe \
  -e GZ_SIM_RESOURCE_PATH=/home/ubuntu/skyfetch/sim/models -v "$(pwd)":/home/ubuntu/skyfetch "$IMAGE" sleep infinity > /dev/null
scripts/lib_measure.sh "$out/ram.tsv" 2 "$NAME" & sampler=$!
dx() { docker exec "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() { docker exec -d "$NAME" /skyfetch_entrypoint.sh bash -c "$*"; }
dxd "source /opt/px4/build/px4_sitl_default/rootfs/gz_env.sh && gz sim -s -r --headless-rendering \
     /home/ubuntu/skyfetch/sim/worlds/skyfetch_lab.sdf > $cin/gz.log 2>&1"
for i in $(seq 60); do dx "gz topic -l 2>/dev/null | grep -q /world/$WORLD/clock" && break; sleep 1; done
dx "gz topic -l" > "$out/topics.txt" 2>&1
dx "gz topic -i -t $TOPIC" > "$out/topic_info.txt" 2>&1 || true
spawn() { dx "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 \
  --req 'sdf_filename: \"/home/ubuntu/skyfetch/sim/models/contact_probe/model.sdf\" name: \"$1\" pose: {position: {x: $2, y: $3, z: $4}}'"; }
probe() {  # name x y z -> count of messages naming a wall/lintel collision within 6 s
  dxd "timeout 8 gz topic -e -t $TOPIC > $cin/contacts_$1.txt 2>&1"; sleep 1.5
  spawn "$1" "$2" "$3" "$4" > "$out/spawn_$1.txt" 2>&1; sleep 7
  grep -cE 'name: "skyfetch_lab_walls::(wall|lintel)_[0-9]+::' "$out/contacts_$1.txt" || true
}
neg=$(probe probe_floor 2.0 2.0 0.3)
pos=$(probe probe_wall 0.05 2.0 0.5)
{
  echo "publishers on $TOPIC: $(grep -c 'Address' "$out/topic_info.txt" || true)"
  echo "negative control (open floor, room A): wall-collision name lines = $neg (want 0)"
  echo "positive control (overlapping west wall): wall-collision name lines = $pos (want > 0)"
  echo "collisions named: $(grep -ohE 'skyfetch_lab_walls::[a-z]+_[0-9]+::[a-z_0-9]+' "$out/contacts_probe_wall.txt" | sort | uniq -c | tr '\n' ';')"
  echo "wsl_used_peak_mb=$(awk 'NR>1{if($2>m)m=$2}END{print m}' "$out/ram.tsv") container_peak=$(awk 'NR>1 && $4!="-"{gsub("MiB","",$4); if($4+0>m)m=$4+0}END{print m}' "$out/ram.tsv") MiB"
} | tee "$out/summary.txt"
[ "${neg:-1}" -eq 0 ] && [ "${pos:-0}" -gt 0 ]
