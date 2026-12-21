# Provenance of copied files

Reference projects are READ-ONLY (CLAUDE.md). Every file copied from them is listed here with its source and sha256.
`tests/test_repo_hygiene.py` checks the sha256 values of the files that exist locally.

| File here | Source | Commit / state | sha256 | Notes |
|---|---|---|---|---|
| `scripts/gpu_lock.sh` | gurdy4 `scripts/gpu_lock.sh` (identical in gurdy3) | gurdy4 bcc7e15, gurdy3 10c0ea8 | `26fc41789c968e7a0d72b624e1508f8c50bbf4312ae8819c18f7c34ee8f045eb` | shared lock, GPU_LOCK_VERSION=2; must stay byte-identical (`tests/test_gpu_lock.py`) |
| `models/detector/det_v32_s.onnx` | gurdy3 `models/detector/det_v32_s.onnx` | **untracked** in gurdy3 (file dated 2026-11-29) | `8388d20fb689665099de66cb537d5133edcf6265f9e9cd7596fe4c086987408a` | **git-ignored, never committed**: trained with Ultralytics (AGPL-3.0). Run with onnxruntime + our own decoder; no `ultralytics` at runtime. Copied with user OK 2026-12-18 |
| `models/detector/det_v32_s.json` | gurdy3 `models/detector/det_v32_s.json` | gurdy3 61bcce3 (committed there) | (see git) | metadata: input 256x320, 12 classes, trainer note |
| `ros2_ws/src/gurdy_description/**` (11 files) | gurdy3 `ros2_ws/src/gurdy_description/` | gurdy3 10c0ea8 (committed) | (see git) | hexapod + arm URDF/xacro, robot.yaml, arm.yaml; unchanged copy |
| `ros2_ws/src/gurdy_control/**` (5 files) | gurdy3 `ros2_ws/src/gurdy_control/` | gurdy3 10c0ea8 | (see git) | JointPDController + CoupledGripperController (C++); unchanged copy |
| `third_party/gurdy_core/gurdy_core/{__init__,robot,kinematics}.py`, `config/gait.yaml` | gurdy3 `gurdy_core/gurdy_core/` | gurdy3 10c0ea8 | (see git) | robot.yaml loader + leg IK used by the spawn launch; unchanged copy |
| `ros2_ws/src/skyfetch_bringup/config/gurdy3_arm_ros2_controllers.yaml` | gurdy3 `ros2_ws/src/gurdy_arm_moveit/config/ros2_controllers.yaml` | gurdy3 10c0ea8 | (see git) | arm / gripper controller params; unchanged copy |
| `ros2_ws/src/skyfetch_bringup/launch/spawn_hexapod.launch.py` | adapted from gurdy3 `ros2_ws/src/gurdy_gazebo/launch/sim.launch.py` | gurdy3 10c0ea8 | - | helper functions verbatim; spawns into a running world, no gz start |
| `ros2_ws/src/gurdy_policy/**` (7 files) | gurdy3 `ros2_ws/src/gurdy_policy/` | gurdy3 10c0ea8 | (see git) | walking policy node (ONNX); unchanged copy; model passed by parameter |
| `third_party/gurdy_core/gurdy_core/{policy_runtime,rl_obs,rl_action,rl_command,gait}.py` | gurdy3 `gurdy_core/gurdy_core/` | gurdy3 10c0ea8 | (see git) | policy runtime + tripod gait used by policy_node; unchanged copy |
| `models/policy/terrain_dr2_15M.onnx` (git-ignored) | gurdy3 `models/terrain_dr2_15M.onnx` (gurdy2's selected walking policy) | gurdy3 10c0ea8 | `37b9314cbcdc812365e3bab60131849c0be6c9b5b65221056e4dbae400fd04da` | user's own PPO policy; ignored by the repo-wide `*.onnx` rule |
| `models/policy/terrain_dr2_15M.json` | gurdy3 `models/terrain_dr2_15M.json` | gurdy3 10c0ea8 | `6c2d90da033e4bbccf6a9080e500e302b624b840081de89bf70bec189cfd5d5d` | policy metadata (obs / action layout) |
| `sim/worlds/default_1ms.sdf` | PX4 v1.17.0 `Tools/simulation/gz/worlds/default.sdf` (BSD-3) | PX4 v1.17.0 (in skyfetch/px4 image) | `e84c7c3e7113294d7045d244dfbd9e4f040f929bc397f2bef88296facc04fc28` | modified copy (PX4 source file sha256 `457a363a22c437b788a4aaf1e2335aa149efce4e5b988cdc108065663cd879b2`): only max_step_size 0.004 -> 0.001 and real_time_update_rate 250 -> 1000 changed (INC-2026-12-18-11) |
| `ros2_ws/src/skyfetch_bringup/config/uav_slam_toolbox.yaml` | gurdy2 `ros2_ws/src/gurdy_navigation/config/slam_toolbox.yaml` | gurdy2 4c7d047 | `4c1ea03cd6d6e5941eb88355be0cb2c1e3cafb7450bf0a97ee92b29ef5a55ef3` | modified copy: odom/base frames uav/, scan /uav/scan, max_laser_range 7.5 |

Values (not files) taken from reference projects:
- `config/safety.yaml`: altitude cap 1.5 m, ceiling margin 0.4 m, person distance 1.5 m, battery 40/30/20 %, landing profile, touchdown 0.3 m/s (gurdy4 `gurdy4_modes/config/modes.yaml`, `docs/flight_control.md` at bcc7e15); arm payload 0.08 kg, grip width 0.07 m, carry 0.08 m/s (gurdy3 `brain/fetch/catalog.py` at 10c0ea8).
- Incident log format: adapted from gurdy4 `docs/incidents/README.md` (bcc7e15).
- Search: the frontier idea (free cells next to unknown, nearest reachable) follows gurdy2 `gurdy_core/gurdy_core/frontier.py` (4c7d047). **Not copied**: rewritten in pure Python in `skyfetch_core/explorer.py` (no numpy, network was down), plus camera-coverage views.
- Hexapod fetch states and failure codes follow gurdy3 `brain/fetch/machine.py` (10c0ea8): ideas only, rewritten in `skyfetch_core/ugv_fetch.py`.
- Object sizes / masses / colours in `skyfetch_core/world_spec.py` and `skyfetch_mock/ugv.py`: gurdy3 `ros2_ws/src/gurdy_gazebo/models/small_*` and `brain/fetch/catalog.py` (10c0ea8).
| `sim/models/objects/small_small_box_purple`, `small_mini_extinguisher_red`, `small_can_yellow`, `small_mini_cone_lime` (+ `meshes/small_mini_cone_lime_p1.obj`), `small_mini_toolbox_red` | gurdy3 `ros2_ws/src/gurdy_gazebo/models/<same name>/` | gurdy3 10c0ea8 (`git show HEAD:`) | (see git) | Unmodified. Generated by gurdy3 `vision/small_objects.py`: self-made procedural models (SDF primitives / generated OBJ), MIT with gurdy3. The detector det_v32_s was trained on renders of these models. Copied 2026-12-21 for S4 (user-chosen dev objects) |
| `sim/models/objects/chair_brown` | gurdy3 `vision/objects.py` `parts("chair")` (part sizes / positions / colour list) | gurdy3 10c0ea8 | (see git) | Re-emitted as one static SDF by us (box parts copied, first colour variant). Self-made procedural model, MIT with gurdy3 |
| `skyfetch_core/detector.py` (letterbox, preprocess, IoU, NMS, decode_yolo, OnnxDetector) | gurdy3 `gurdy_core/gurdy_core/vision/detector.py` | gurdy3 10c0ea8 | (see git) | Copied with changes: class names from `models/detector/det_v32_s.json`; PIL only imported when a resize is needed (320x240 needs none). numpy + onnxruntime, no ultralytics |
| `skyfetch_core/low_obstacles.py` `depth_to_points`, `fit_floor` | gurdy3 `gurdy_core/gurdy_core/low_obstacles.py` | gurdy3 10c0ea8 | (see git) | Copied unchanged (RANSAC floor plane). The drone parts (map frame, lean correction, persistent cells with seen-through clearing, lidar-wall filter, block height) are new |
