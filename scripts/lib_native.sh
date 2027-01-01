#!/usr/bin/env bash
# flag box_native_exec (BOX_NATIVE=true): sourced by s3_run.sh / s5c_hexapod.sh on a rented Vast box, where the box IS
# the container (set up by tools/demo_film/box_setup.sh: PX4 at /opt/px4, the repo at /home/ubuntu/skyfetch, the same
# /skyfetch_entrypoint.sh). dx / dxd run the command directly; every background command gets its own process group,
# recorded in $NATIVE_PGIDS; native_cleanup stops exactly those groups (never a broad kill).
#   native_env KEY=VALUE ...   exports the variables the laptop passes with `docker run -e`
# GZ_IP=127.0.0.1 (SubVLA on Vast): gz-transport on loopback, as inside the laptop's --network none containers
native_env() { local kv; for kv in "$@"; do export "$kv"; done; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1; }
dx() { /skyfetch_entrypoint.sh bash -c "$*"; }
dxd() {
  : "${NATIVE_PGIDS:?NATIVE_PGIDS not set}"
  setsid /skyfetch_entrypoint.sh bash -c "$*" > /dev/null 2>&1 < /dev/null &
  echo $! >> "$NATIVE_PGIDS"
}
native_cleanup() {
  [ -f "${NATIVE_PGIDS:-}" ] || return 0
  local pg
  while read -r pg; do kill -TERM -- "-$pg" 2>/dev/null || true; done < "$NATIVE_PGIDS"
  sleep 3
  while read -r pg; do kill -KILL -- "-$pg" 2>/dev/null || true; done < "$NATIVE_PGIDS"
}
