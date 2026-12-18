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

Values (not files) taken from reference projects:
- `config/safety.yaml`: altitude cap 1.5 m, ceiling margin 0.4 m, person distance 1.5 m, battery 40/30/20 %, landing profile, touchdown 0.3 m/s (gurdy4 `gurdy4_modes/config/modes.yaml`, `docs/flight_control.md` at bcc7e15); arm payload 0.08 kg, grip width 0.07 m, carry 0.08 m/s (gurdy3 `brain/fetch/catalog.py` at 10c0ea8).
- Incident log format: adapted from gurdy4 `docs/incidents/README.md` (bcc7e15).
- Search: the frontier idea (free cells next to unknown, nearest reachable) follows gurdy2 `gurdy_core/gurdy_core/frontier.py` (4c7d047). **Not copied**: rewritten in pure Python in `skyfetch_core/explorer.py` (no numpy, network was down), plus camera-coverage views.
- Hexapod fetch states and failure codes follow gurdy3 `brain/fetch/machine.py` (10c0ea8): ideas only, rewritten in `skyfetch_core/ugv_fetch.py`.
- Object sizes / masses / colours in `skyfetch_core/world_spec.py` and `skyfetch_mock/ugv.py`: gurdy3 `ros2_ws/src/gurdy_gazebo/models/small_*` and `brain/fetch/catalog.py` (10c0ea8).
