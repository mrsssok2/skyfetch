#!/usr/bin/env bash
# Gazebo GPU camera check (box setup; the same script is tested on the laptop). Starts tools/demo_film/render_test.sdf
# headless, waits up to LIMIT_S (default 180) for one frame on /render_test/image, logs every attempt's topic output
# and the GL_RENDERER line of Gazebo's own ogre2.log (SubVLA's check). GZ_IP=127.0.0.1 as SubVLA on Vast: on a box
# with a real network card gz-transport otherwise announces an interface where the data may never arrive (box 69373737:
# /film/image listed, no message). Stops only the process group it started.
#   render_test.sh LOG_DIR   -> exit 0 = a frame arrived
set +u
D=${1:?log dir}; LIMIT_S=${LIMIT_S:-180}; mkdir -p "$D"
R=$(cd "$(dirname "$0")/../.." && pwd)
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=render_test GZ_IP=127.0.0.1
setsid gz sim -s -r --headless-rendering "$R/tools/demo_film/render_test.sdf" > "$D/render_test_gz.log" 2>&1 & g=$!
: > "$D/render_test_topic.log"
ok=1; t0=$(date +%s)
while [ $(( $(date +%s) - t0 )) -lt "$LIMIT_S" ]; do
  out=$(timeout 10 gz topic -e -t /render_test/image -n 1 2>&1 | head -c 300)
  { echo "== $(( $(date +%s) - t0 )) s"; echo "topics: $(timeout 5 gz topic -l 2>&1 | tr '\n' ' ')"; echo "echo: ${out:-<nothing>}"; } >> "$D/render_test_topic.log"
  echo "$out" | grep -q "width" && { ok=0; break; }
  sleep 3
done
echo "frame=$([ $ok = 0 ] && echo yes || echo no) after $(( $(date +%s) - t0 )) s" >> "$D/render_test_topic.log"
grep -h "GL_RENDERER" ~/.gz/rendering/ogre2.log >> "$D/render_test_topic.log" 2>/dev/null || echo "no ogre2.log GL_RENDERER line" >> "$D/render_test_topic.log"
kill -- -$g 2>/dev/null; sleep 2; kill -9 -- -$g 2>/dev/null
tail -3 "$D/render_test_topic.log"
exit $ok
