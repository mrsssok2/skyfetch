#!/usr/bin/env bash
# INSIDE the skyfetch/px4 container: build our ROS packages (colcon, into the repo's git-ignored ros2_ws/{build,install})
# (`$0 OUT build`, before gz starts) and spawn the hexapod (`$0 OUT`) with arm, standing at home (1, 3), controllers active. $1 = output folder (container path).
set -eo pipefail
out=$1
source /opt/ros/jazzy/setup.bash
source /opt/px4_ws/install/setup.bash
cd /home/ubuntu/skyfetch/ros2_ws
if [ "${2:-}" = build ]; then           # step 1, BEFORE gz starts: the controller manager runs inside the gz server and
                                        # finds gurdy_control only if install/ is in its environment (INC-2026-12-18-07)
  colcon build --packages-select gurdy_description gurdy_control gurdy_policy skyfetch_bringup skyfetch_uav \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF > "$out/colcon.log" 2>&1 \
    || { tail -30 "$out/colcon.log"; exit 1; }
  echo "workspace built"; exit 0
fi
source install/setup.bash
export PYTHONPATH=/home/ubuntu/skyfetch/third_party/gurdy_core:$PYTHONPATH
nohup ros2 launch skyfetch_bringup spawn_hexapod.launch.py world:=default x:=1.0 y:=3.0 sensors:=${SENSORS:-false} > "$out/hexapod.log" 2>&1 &
for i in $(seq 120); do
  ros2 control list_controllers 2>/dev/null | grep -q "joint_pd_controller.*active" && break; sleep 1
done
ros2 control list_controllers > "$out/controllers.txt" 2>&1 || true
grep -q "joint_pd_controller.*active" "$out/controllers.txt" || { echo "controllers not active"; tail -30 "$out/hexapod.log"; exit 2; }
sleep 10                                                    # arm fold goal + settle
gz model -m gurdy -p > "$out/hexapod_pose.txt" 2>&1 || true
echo "hexapod standing (controllers active)"
