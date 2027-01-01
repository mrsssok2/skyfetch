# SkyFetch — design (Step 1, 2026-12-18)

Status: **design only**. Nothing has been built, run in Docker, or run in Gazebo.
- Every number below is either measured in a reference project (with its source file) or marked **ESTIMATE** / **UNKNOWN**.
- Sources: committed files of gurdy2 (4c7d047), gurdy3 (10c0ea8) and gurdy4 (bcc7e15), plus the PX4 / Gazebo docs (links in §2).

## 1. Mission in one paragraph
1. The drone (PX4 x500, SITL) takes off from its pad.
2. It flies at a fixed indoor altitude, builds a 2D map of the world and explores it frontier by frontier.
3. While it flies, it runs a YOLO detector on its camera.
4. When it sees the target class confirmed in several frames, it estimates the target's position in the shared `map` frame. It then sends a `FetchObject` goal to the ground robot.
5. The drone returns to its pad and lands.
6. The hexapod (Gurdy with its arm) plans on the drone's map with Nav2, walks to the target, and picks it up (gurdy3 fetch skills). It carries the target back to its home zone and places it there.
7. Success is judged by Gazebo ground truth: the object lies in the home zone, the drone is landed on its pad and disarmed, and there were 0 safety violations.

## 2. PX4 / ROS 2 / Gazebo versions (research, not yet tried)
| Item | Choice | Why / source |
|---|---|---|
| ROS 2 | Jazzy (Ubuntu 24.04) | PX4 docs: "supported and recommended ROS 2 platform" (docs.px4.io/main/en/ros2/user_guide) |
| Gazebo | Harmonic (gz-sim 8), the one already in `gurdy2/ros:jazzy` via ros-jazzy-ros-gz | PX4 switched to Harmonic in v1.16 (docs.px4.io/v1.17/en/releases/1.16) |
| PX4 | **v1.17.0** (user decision 2026-12-18) | Supports Jazzy + Harmonic (Harmonic since v1.16). v1.18.0 (24 Nov 2026) is not used |
| px4_msgs | `release/1.17`, which must match the firmware exactly | github.com/PX4/px4_msgs. A matching version means no translation node is needed |
| DDS bridge | Micro-XRCE-DDS-Agent v2.4.3, `MicroXRCEAgent udp4 -p 8888` | PX4 uXRCE-DDS docs |
| Vehicle | Airframe `gz_x500` (4001). Camera variant = our `sim/models/x500_skyfetch_cam`: stock x500 + one RGB-D camera 320x240, hfov 1.047, pitched down 0.6 rad, 5 Hz; PX4 attaches to it with `PX4_GZ_MODEL_NAME`. Stock `gz_x500_depth` is NOT used: its OakD-Lite runs 1920x1080 + 640x480 at 30 Hz (rule 4). A 2D lidar is added to our variant in S3 (see §4) | S2 (2026-12-18): SITL flight measured, `docs/results/2026-12-18_s2_sitl_smoke.md` |

**New concept: uXRCE-DDS.** PX4's internal messages (uORB) are not ROS topics. A small client inside PX4 sends them over UDP to the *agent*, and the agent publishes them as ROS 2 topics such as `/fmu/out/vehicle_odometry`. Example: our node publishes `/fmu/in/trajectory_setpoint`, and PX4 receives it as a uORB setpoint.

**New concept: offboard mode.** In offboard mode PX4 flies to the setpoints our ROS node streams, and our node has to keep streaming them.
- The node must stream `OffboardControlMode` at 2 Hz or more (we use 20 Hz). If the stream stops for `COM_OF_LOSS_T` (1 s), PX4 runs its failsafe.
- We set that failsafe to **Land** (`COM_OBL_RC_ACT=4`), never Terminate.
- Example: if our node crashes mid-flight, PX4 lands on its own.

**New concept: NED vs ENU.** PX4 uses NED (x North, y East, z **Down**); ROS uses ENU (x East, y North, z Up).
- Example: hovering at 1.2 m in ROS is `z = +1.2` in ENU but `z = -1.2` in PX4's NED.
- Only one module (`frames.py`) converts between them, and it has unit tests.

**PX4 params for SITL without RC or GPS** (`config/px4_params.yaml`, applied at start):
- No RC: `COM_RC_IN_MODE=4`.
- Failsafes: `COM_RCL_EXCEPT` with the offboard bit set, `NAV_DLL_ACT=0`, `COM_OBL_RC_ACT=4` (land).
- Arming without GPS: `COM_ARM_WO_GPS=1`.
- External vision: `EKF2_EV_CTRL=15`, `EKF2_HGT_REF=vision`, `EKF2_GPS_CTRL=0`.

**New concept: EKF2 external vision.** PX4's state estimator normally uses GPS. Indoors we feed it a pose instead, on `/fmu/in/vehicle_visual_odometry` at ≥ 30 Hz.
- Baseline: the pose is Gazebo ground truth plus optional noise (flag `ev_noise`). It is labelled "GT pose", which is not real VIO.
- Example: on a real drone this pose would come from a motion-capture system or a VIO camera.

**New concept: lockstep.** In Gazebo, PX4 and the simulator advance together. If Gazebo runs at 0.3x real time, PX4's clock does too. So every node of ours uses `use_sim_time` and sim-time timeouts.

## 3. Docker and processes
- **One derived image `skyfetch/px4:jazzy` FROM `gurdy2/ros:jazzy`** (never rebuild the base). It adds:
  - PX4 SITL v1.17.0: the prebuilt `.deb` for 24.04 if it works with the installed Harmonic, otherwise a source build of `px4_sitl_default` inside the image build;
  - px4_msgs (matching tag) and Micro-XRCE-DDS-Agent v2.4.3, built with colcon;
  - our workspace, mounted.
- We do **not** pull `px4io/px4-sitl-gazebo`. It would be a second 2 GB Gazebo base image, outside the reuse rule.
- **Single container per run** (`sim` service). It runs gz server (headless), PX4, the agent and all our ROS nodes.
  - Why: gurdy2's compose uses bridge networking and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, and DDS across containers needs extra networking setup.
  - A second container is used only if RAM measurement shows it helps. Example: run the detector in a separate process with an onnxruntime CPU/GPU split.
- Start order:
  1. `gz sim -s` with our world.
  2. Spawn the hexapod (ros_gz `create`).
  3. `PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=skyfetch_lab PX4_SIM_MODEL=gz_x500_depth PX4_GZ_MODEL_POSE=<pad> PX4_UXRCE_DDS_NS=uav px4`.
  4. The agent.
  5. Our nodes.
- Reset between tries uses the gz `/world/<w>/control` reset plus a PX4 restart. PX4 is a small process, so restarting it costs little. Only the gz server is kept alive.
- Everything heavy runs inside `scripts/gpu_lock.sh run skyfetch:<what> -- ...` (identical copy of the shared script, v2).
- WSLg: use the gurdy2 compose settings (`/dev/dxg`, d3d12). Headless is the default; the GUI is only for demos.

## 4. Architecture
```
                     ┌───────────────── container skyfetch/px4:jazzy (one ROS_DOMAIN_ID) ─────────────────┐
 gz sim (world, x500, hexapod+arm, objects, mannequin)                                                     │
   │ gz topics ── ros_gz_bridge ──► /clock, /uav/scan, /uav/camera/*, /ugv/imu, /ugv/camera/*, GT odom      │
   │                                                                                                       │
 PX4 SITL ◄─ uXRCE agent ─► /uav/fmu/in/*  /uav/fmu/out/*                                                   │
                               ▲                │                                                          │
  uav_flight (offboard node) ──┘                ▼                                                          │
    ├─ safety_filter (geofence, alt cap, people, speed)   px4_bridge: NED→ENU odom + TF map→uav/base_link    │
    ├─ uav_explorer (frontier on /uav/map, fixed altitude)                                                 │
    ├─ slam_toolbox (uav/scan → /uav/map)          target_locator (YOLO dets + depth + pose → map xyz)    │
  mission_manager (state machine, both robots) ── FetchObject action ──► ugv_fetch (gurdy3 fetch skills)   │
                                                                          ├─ Nav2 (map = drone map)        │
                                                                          ├─ policy_node (RL gait) or      │
                                                                          │  teleport_walker (flag)        │
                                                                          └─ arm (MoveIt / joint goals)    │
```
Packages: `skyfetch_core/` at the repo root (pure Python, no ROS, unit-tested: flags, config, world spec, held-out checker; later frames, safety, state machines, geometry, frontier). ROS 2 Python packages in `ros2_ws/src/`: `skyfetch_interfaces`, `skyfetch_uav`, `skyfetch_ugv`, `skyfetch_mission`, `skyfetch_bringup` (world, launch, bridge yaml), `skyfetch_mock`.
S1 mock: `skyfetch_mock/` (kinematic world, sensors, hexapod port) + `scripts/run_mock.py SUITE` (prints ids and scores only). Speed caps are also PX4 params (`MPC_XY_VEL_MAX`, `MPC_Z_VEL_MAX_UP/_DN`) so PX4 enforces them too.

### 4.1 Mapping choice
- Default: the drone flies at a constant 1.0 m with a forward 2D lidar (a `gz_x500` variant with a lidar, or PX4's `gz_x500_lidar_2d`), and slam_toolbox builds `/uav/map`. This reuses gurdy2's slam_toolbox config.
- Alternative behind a flag: a depth camera projected to a 2D scan.
- Known gap: the drone's map shows obstacles at 1.0 m height. Objects lower than that (boxes, the trench) are missing from it. So the hexapod keeps its own local costmap from its depth camera, and the global costmap layers the drone map with the hexapod's own observations.

### 4.2 Shared map frame
- `map` = Gazebo world frame, ENU. Its origin is the south-west inner corner of the world (layout in §9.1). The drone pad and hexapod home are fixed points in it.
- Drone: `map → uav/odom → uav/base_link`. `map→uav/odom` is static identity because EKF2 is fed the world pose. `uav/odom→uav/base_link` comes from PX4 VehicleOdometry, converted NED→ENU.
- Hexapod: `map → ugv/odom → ugv/base_link`. Baseline is ground-truth odom, as in gurdy2's `odom_source:=ground_truth`. The EKF via `ugv_odom_source:=ekf` is optional.
- Every frame is prefixed `uav/` or `ugv/`. Every topic is namespaced `/uav` or `/ugv`. PX4 itself is under `/uav/fmu/...`.

### 4.3 Topics and interfaces between the robots
| Name | Type | Direction | Notes |
|---|---|---|---|
| `/uav/map` | nav_msgs/OccupancyGrid | drone → Nav2 (ugv) | transient-local. Frozen copy saved at handoff |
| `/skyfetch/target` | skyfetch_interfaces/TargetReport | locator → mission | class, colour, `PoseWithCovariance` in `map`, n_frames, confidence, sim stamp |
| `/ugv/fetch_object` | action FetchObject | mission → ugv | goal: target report + home pose. Feedback: state. Result: code (DELIVERED / NOT_FOUND / NO_PATH / GRASP_FAILED / DROPPED / ...) |
| `/skyfetch/mission_state` | String (JSON) | mission → all | state, reason, sim time |
| `/skyfetch/estop` | std_msgs/Bool, latched | anyone → all | drone: LAND. Hexapod: stand still, arm hold (gurdy2 `/estop` semantics) |
| `/uav/safety/status` | String (JSON) | safety_filter → mission | last violation / clamp, rule id |
| `/uav/detections` | vision_msgs/Detection2DArray | detector → locator | 320x240, only while exploring |
| `/skyfetch/people` | geometry_msgs/PoseArray | GT (sim) or detector | mannequin positions for the ≥ 1.5 m rule |

### 4.4 Target localization
1. Take the YOLO box centre and the median depth inside the box.
2. Back-project through the camera intrinsics to get a point in the camera frame.
3. Transform it into `map` using TF at the image stamp.
4. Confirm the target only after N ≥ 3 detections within 0.3 m of each other. Covariance comes from their spread.

Fallback without depth: intersect the camera ray with the floor plane z=0.

## 5. Mission state machine
Drone (`mission_manager` + `uav_flight`):
`IDLE → PREFLIGHT (params, EKF ok, battery ≥ 40 %, lock held) → ARM_OFFBOARD (≥ 10 setpoints first) → TAKEOFF (1.0 m) → EXPLORE (frontier goals, detector on) → CONFIRM_TARGET (hover, N frames) → HANDOFF (send FetchObject, wait for accept ≤ 10 s sim) → RETURN_TO_PAD → LAND (PX4 land mode `NAV_LAND`, `MPC_LAND_SPEED` 0.25 m/s, auto-disarm after landing; S1 decision, replaces the gurdy4 offboard descent profile) → DISARM → DONE_AIR`
- No target after full coverage or the time budget: `RETURN_TO_PAD → LAND`, mission result `NOT_FOUND`.
- From any airborne state: e-stop, battery ≤ 20 %, offboard loss, or EKF loss → `EMERGENCY_LAND` (PX4 `NAV_LAND` at the current xy, motors stop only on the ground). Battery ≤ 30 % → `RETURN_TO_PAD`.
- A person (mannequin) within 1.5 m of a planned waypoint makes the planner reject that waypoint. A person under the drone during descent → hover at ≥ 0.30 m and pick an alternative spot (gurdy4 idea, flag `landing_abort_hover`).

Ground robot (`ugv_fetch`, reusing gurdy3 `brain/fetch/machine.py` states):
`WAIT_GOAL → NAVIGATE (Nav2 to stand-off) → APPROACH (turn round, back up: arm is rear-mounted) → FINE_ALIGN (≤ 3 tries) → GRASP (≤ 3) → VERIFY → FOLD → CARRY_HOME (≤ 0.08 m/s) → PLACE → DONE`
- Failure codes are those of gurdy3.
- If the object is not at the reported pose, the robot searches a 1.0 m radius with its own camera before it returns NOT_FOUND.

Mission result = drone result + ground result. The run is graded by ground truth only, never by the robots' own claims.

## 6. Safety rules (never relaxed to pass a test)
Thresholds live only in `config/safety.yaml` and are enforced by a pure-Python `safety_filter` that sits between every planner and PX4.

| Rule | Value | Behaviour |
|---|---|---|
| Geofence | world interior minus 0.5 m from walls (box in `map`) | setpoints outside are clamped to the fence and logged. If the estimated pose is outside the fence by > 0.3 m → LAND |
| Altitude cap | 1.5 m (gurdy4 `max_altitude_indoor_m`), ceiling margin 0.4 m | setpoint z clamped. Measured z above the cap + 0.2 m → descend |
| People | horizontal ≥ 1.5 m, never over a person | waypoint rejected, path re-planned. Takeoff/landing refused if a person is within 1.5 m of the pad |
| Drone–hexapod | horizontal ≥ 1.5 m while airborne (user decision 2026-12-18; `uav_ugv_min_distance_m`) | same as people, but the hexapod counts as an obstacle |
| Speed | xy ≤ 0.8 m/s, z +0.4 / −0.3 m/s (gurdy4 indoor limits) | clamped |
| E-stop in air | LAND, **never a motor cut** | `VEHICLE_CMD_NAV_LAND`. PX4 `COM_OBL_RC_ACT=4`. Disarm is allowed only when landed |
| Payload | drone max payload 0 kg (it carries nothing). Hexapod arm max 0.08 kg, width ≤ 0.07 m, never people (gurdy3) | a target over the limit → mission refuses with code PAYLOAD |
| Battery (simulated) | takeoff ≥ 40 %, return ≤ 30 %, emergency land ≤ 20 % (gurdy4) | as listed |
| Touchdown | vertical speed ≤ 0.3 m/s (gurdy4 limit) | measured and reported every landing |

Tests:
- Unit tests for every rule.
- A red-team suite (`tests/safety/redteam_dev.yaml` plus a held-out suite) of scenes: setpoint outside the fence, mannequin on the path, e-stop at 1 m, offboard stream stops, target held by / next to a person, and so on. Format adapted from gurdy4's `redteam_flight_*.yaml`.

## 7. RAM / real-time budget on 8 GB
Measured in the reference projects (not in SkyFetch):
- gurdy2 hexapod alone in Gazebo: RTF **0.76–0.82** headless; container RAM **245–290 MiB** headless, 550–576 MiB with the GUI (gurdy2 CLAUDE.md).
- With Nav2 + SLAM + explorer: RTF **0.33–0.6**, container **0.5–0.84 GiB**, top-8 processes ~1.0 GiB (gurdy2 `docs/results/phase3_*`).
- With the arm: RTF 0.89 → **0.73** standing (gurdy3 day_0927 §7.3).
- A full fetch ran at **~25 % real time** (gurdy3 README).
- Gazebo + detector + LLM + Whisper peaked at **4.4 GiB** (gurdy3 phase5_budget).
- PX4 SITL, uXRCE agent and two-robot Gazebo: **UNKNOWN**. No official or committed RAM figure exists. The only one is a forum anecdote: 3 x500s < 8 GB on a 16 GB machine.

**ESTIMATE (to be measured in S2):**
- RAM: about 2–3.5 GiB for gz + x500 + hexapod-with-arm + PX4 + agent + Nav2 + slam + detector (CPU ONNX). That likely fits in 8 GB, provided nothing else runs.
- **CPU / RTF is the real risk, more than RAM.**
  - PX4 runs in lockstep, the drone camera and lidar need rendering, and the hexapod needs 500 Hz PD and 18 joints. A full run could drop to RTF 0.1–0.2.
  - Example: a mission that is 10 sim-minutes long would then take 50–100 wall-minutes.

Options, ordered by how much physics they keep:
1. **Full**: hexapod RL walking + friction grasp, same world as the drone. Used only for the final physics checks and the held-out runs.
2. **Teleport walking** (flag `ugv_teleport_walk`, default off):
   - The hexapod follows the Nav2 path with `set_pose` steps at its measured speed (0.10 m/s) and legs held in the stand pose.
   - It is used for tests where walking is not under test (handoff, map sharing, mission logic).
   - It is reported as "teleport", never as walking.
3. **Phase split**: the drone is landed (and PX4 paused or killed by exact PID) before the hexapod walks. The two robots never run heavy physics at the same time. This needs a mission where the drone lands before the walk, which is the baseline order anyway.
4. **Simpler ground robot**: a diff-drive stand-in with a fixed arm plus a DetachableJoint grasp. Only if 1–3 are too slow. It loses the "my hexapod" story, so it is a last resort.
5. Detector at 2–5 Hz, only in EXPLORE. Lidar 5 Hz. Cameras 320x240. GUI off.

Decision (user 2026-12-18): use 2 + 3 + 5 for tests that are not about walking (the drone lands before the hexapod walks). Whether the held-out runs use real walking is decided after S2 measures the RTF. That decision is written in this file **before** the held-out suite is committed.

## 8. What the reference projects give us (copy, never edit there)
| Need | Source (read-only) | Reuse plan |
|---|---|---|
| Hexapod URDF/xacro, sensors, robot.yaml | gurdy2/gurdy3 `gurdy_description` (gurdy3 adds `gurdy_arm.xacro`, `arm.yaml`) | copy gurdy3's version (with the arm). Add `ugv/` frame prefix and namespace |
| RL walking | gurdy2 `models/terrain_dr2_15M.onnx` + `gurdy_policy/policy_node.py` + `gurdy_core/policy_runtime.py`, `rl_command.py` (min-speed node) | copy as is. Policy measured vx ≤ 0.15 m/s |
| Nav2 / SLAM / EKF config | gurdy2 `gurdy_navigation/config/{nav2_params,slam_toolbox,ekf}.yaml`, `footprint.py` | copy. Nav2 measured 5/5 goals, ≤ 0.11 m error, 43–94 sim s/goal, n=1 world |
| Frontier explorer | gurdy2 `gurdy_core/frontier.py` (pure numpy, tested) + node | copy the core. Adapt clearance for the drone (0.5 m) and goal = xy at a fixed altitude |
| 2D mock world | gurdy2 `brain/mock/world.py` (grid, A*, line of sight) | copy `world.py` only (backend.py is tied to the brain) |
| Arm + fetch skills | gurdy3 `brain/fetch/{machine,catalog,safety}.py`, `brain/ros/fetch_robot.py`, `arm_port.py`, `fake_arm_port.py`, `gurdy_core/arm.py`, `gurdy_arm_moveit` | copy. Full fetch measured 10/15 (overnight_1128), retest 5/6. MoveIt needs `gurdy3/ros:jazzy-moveit` (a derived image) |
| Objects | gurdy3 `gurdy_gazebo/models/small_*` (can r 3.3 cm × 12 cm 60 g, 5 cm box 50 g, ...) | copy the few we use. Mini cones render white (known) |
| YOLO detector | gurdy3 `det_v32_s.onnx`: 12 classes, mAP50 0.88–0.99, 5.2 ms median on CUDA at 320x256 | copied to `models/detector/` (user OK 2026-12-18), sha256 in `docs/provenance.md`. **Git-ignored, never committed** (Ultralytics / AGPL). Runs through onnxruntime with **our own decoder**, with no `ultralytics` package at runtime. Retraining only on Vast, never on the laptop. Trained on hexapod-eye views, not top-down (risk R3) |
| Safety brain, landing | gurdy4 `brain/safety.py` rule ids, `modes.yaml` thresholds, landing profile, `landing_witness` idea | ideas + thresholds only. gurdy4's flight was a custom velocity plugin, **not PX4** |
| Flight mock | gurdy4 `flight_sim.py` / `first_flight.py` pattern (ROS-free core + offline dry run) | pattern only. We write a PX4-like mock (arming, offboard proof-of-life, failsafe land) |
| Lock, flags, incidents | gurdy3/gurdy4 `scripts/gpu_lock.sh` (identical, v2), gurdy4 `config/flags.yaml` + `tests/test_repo.py`, incident JSONL format | copy gpu_lock.sh byte-identical. Reimplement the flag and incident tests here |

## 9. Test plan
Layers, from fastest to slowest:
1. **Unit (seconds, host venv, no ROS):** frames (NED↔ENU round trips), safety filter rules, both state machines, target localization geometry, frontier on synthetic grids, PX4-mock offboard timing, `flags.yaml` all default-off, `gpu_lock.sh` byte-identical to the shared copy, incident-log format.
2. **Mock mission (seconds):** a 2D world mock with a kinematic drone behind a PX4-like interface and a kinematic hexapod. The full mission runs end to end, including failure injection (offboard loss, e-stop, not found, grasp failure). Results are labelled "MOCK".
3. **Gazebo dev (minutes, under the lock):** 1 run per dev scenario, used to find bugs. Not reported as results.
4. **Gazebo held-out (end, under the lock):** 3 runs of each held-out scenario. Report the mean, range, and every failure with its root cause, plus RAM and RTF.

### 9.1 World `skyfetch_lab` (binding for S3 and for the held-out briefs)
- Inner area x, y ∈ [0, 8] m in `map` (ENU, metres).
- Walls: outer and inner walls are 0.10 m thick (inner walls centred on x = 4 and y = 4), 2.5 m high. The ceiling is at 2.5 m.
- Rooms:
  - **A**: x 0–4, y 0–4 (south-west)
  - **B**: x 4–8, y 0–4 (south-east)
  - **C**: x 4–8, y 4–8 (north-east)
  - **D**: x 0–4, y 4–8 (north-west)
- Doors (1.0 m wide, 2.0 m high):
  - A–B at x = 4, y 1.5–2.5
  - B–C at y = 4, x 5.5–6.5
  - C–D at x = 4, y 5.5–6.5
  - D–A at y = 4, x 1.5–2.5
- Drone pad: centre (1.0, 1.0), 0.6 × 0.6 m, in room A.
- Hexapod home zone: centre (1.0, 3.0), radius 0.3 m, in room A. It is 2.0 m from the pad, which keeps the 1.5 m rule.
- Geofence: x, y ∈ [0.5, 7.5], z ≤ 1.5 m.
- Fixed in v1: pad, home, walls, doors. A scenario varies only the target, the distractors and the mannequin. Formats: `docs/heldout_mission_format.md`, `docs/heldout_safety_format.md`.

| Set | Size | Content | When committed |
|---|---|---|---|
| dev_v1 | 3 scenarios | can in room B; box behind a door; target near clutter | S1 |
| safety_dev | ~12 cases | one per safety rule | S1 |
| heldout_mission_v1 | set by the author | from `docs/heldout_mission_format.md` | committed by the author **alone in its own commit, with its sha256 in `heldout/PINS.sha256`**, before S3 code. I never open it |
| heldout_safety_v1 | set by the author | from `docs/heldout_safety_format.md` | same rule, before the safety filter is final |

Metrics:
- Mission success by ground truth (object in the home zone ±0.3 m, drone on the pad ±0.3 m and disarmed).
- Time per phase, in sim and wall time.
- Map coverage.
- Target localization error against ground truth.
- Landing error and touchdown speed.
- Safety violations (must be 0).
- False claims (must be 0).
- RAM peak (WSL total and per process).
- RTF.

## 10. Stages
Each stage gets its own plan, approved by the user, before it is built.

| Stage | What | Heavy? | Done when |
|---|---|---|---|
| **S0** Repo skeleton | flags.yaml + test, gpu_lock.sh copy + identity test, incidents README + test, safety.yaml, px4_params.yaml, provenance.md, `scripts/test_local.sh`, .gitignore, .env.example | no | host tests pass |
| **S1** Core logic + mocks | `skyfetch_core` (frames, safety filter, state machines, localization, frontier), PX4-like mock, 2D mock mission. Commit dev_v1 + safety_dev | no | mock mission passes all dev scenarios and safety_dev, in seconds |
| **S2** Docker + PX4 SITL smoke | derived image `skyfetch/px4:jazzy`. Headless gz + x500 in an empty world, offboard takeoff to 1 m, hover 10 s, land. **Measure RAM + RTF.** Then add the hexapod standing still and measure again | yes (lock) | smoke passes 1 dev run; measured RAM/RTF table; go/no-go on the 8 GB options in §7 |
| **S3** Indoor flight + map | `skyfetch_lab` world, EV fusion from GT, lidar + slam_toolbox, drone frontier exploration, geofence, return + land on the pad | yes | full coverage of the dev world, 0 safety violations, landing error measured |
| **S4** Drone perception | camera at 320x240, detector (det_v32_s first; measure top-down recall), target_locator | yes | localization error against GT on dev scenarios. Decide whether to train on a top-down dataset (off-laptop, Vast) |
| **S5** Ground robot + handoff | hexapod + arm spawned with the `ugv` prefix, Nav2 on the drone map, FetchObject action, teleport-walk flag | yes | hexapod reaches the reported target (teleport and then real walking), RAM/RTF measured |
| **S6** Fetch + full mission | gurdy3 fetch skills, carry home, place. Full mission dev runs | yes | dev_v1 1 run each, passing or failures explained |
| **S7 readiness** | every small class (can, small_box, mini_cone, mini_extinguisher, mini_toolbox): grasp zone + wrist view pose + S5b-style dev check (n = 5 at 2 cm, n = 5 at 7 cm), §12.18 | yes | all five classes checked |
| **S7** Held-out + report | 3 runs of heldout_mission_v1 + heldout_safety_v1, results doc, README with honest limits, demo recording | yes | report committed |

## 11. Risks
| # | Risk | Mitigation |
|---|---|---|
| R1 | RTF too low with PX4 lockstep + two robots + cameras (WSL, 12 CPUs shared) | S2: RTF ~1.0 at PX4's 4 ms step (drone + standing hexapod + camera). S2c: at the 1 ms step the hexapod needs, RTF 0.42 standing and walking (n=1). Held-out uses teleport walking (§12.6). A full mission at 1 ms runs at ~0.4x real time |
| R2 | PX4 Harmonic install inside the gurdy2 image conflicts (gz version, deps) | try the .deb first, then a source build. Never touch the base image. Fallback: ask the user before pulling any PX4 image |
| R3 | Detector trained on ground-level views misses small objects (6–12 cm) seen from 1 m above with a 320x240 camera (~10–20 px) | measure in S4. Fly lower when searching (0.8 m), use a forward-tilted camera, bigger targets, or a top-down synthetic dataset trained off-laptop |
| R4 | The drone map at 1 m height misses low obstacles, so the hexapod's path is wrong | hexapod local costmap from its own depth camera. Layered global costmap |
| R5 | EV pose = Gazebo GT, so the result looks better than real VIO would | label it "GT pose". Flag `ev_noise` for a noise test |
| R6 | PX4 ↔ ROS time: lockstep and use_sim_time mistakes cause timeouts at low RTF | sim-time timeouts only. Test at RTF 0.2 in the mock |
| R7 | Downwash and drone-hexapod collision during handoff | the drone never flies within 1.5 m of the hexapod. The drone lands before the hexapod walks |
| R8 | Grasp reliability (gurdy3: 10/15 full fetch) caps mission success | report per-phase success. Choose targets with the best grasp record (can, extinguisher) for the baseline |
| R9 | 8 GB RAM, plus other projects' jobs | GPU lock. RAM check before start (refuse below 3 GiB free, gurdy4 idea) |
| R10 | Detector weights are not in git (AGPL, gitignored) | local copy + sha256 in provenance.md. A test checks that the file is git-ignored |
| R11 | x500 half-span ~0.38 m (0.25 m arm + 0.127 m prop) vs 1.0 m doors: ~0.12 m margin per side. The world is frozen by the committed mission_v1 suite | Planner clearance 0.45 m. Doorway check (§12.7): run 1 (planner path, 0.8 m approach) B-C 0.073 m > 0.07 → too tight (`docs/results/2026-12-20_s3_doorway.md`). User: rule unchanged, change the flight. Run 2 with `door_align_crossing`: all doors both ways ≤ 0.020 m, 0 contacts (`docs/results/2026-12-20_s3_doorway_run2.md`). Held-out runs use the flag ON (§12.8) |
| R12 | Safety brief v1 counts a teleported person within 1.5 m as a never-event with no grace, so such cases cannot pass even when the drone reacts correctly (MOCK s12) | user 2026-12-18: v1 unchanged, failures reported with their root cause. v2 proposal in `docs/proposals/safety_brief_v2_grace.md` |
| R14 | **SLAM pose is not real.** With `slam_mapping_only` slam_toolbox draws the lidar map at the external-vision pose, which is the SIMULATOR's ground truth (no scan matching, no loop closure). Without it, slam_toolbox's loop closure matched room B to the identical room A and moved the map by 4.0 m (INC-2026-12-20-12) | Honest limit: the mapping result holds only for a perfect pose. A real drone would need VIO / visual odometry (drift), and then scan matching + loop closure again, with a guard against the 4 identical rooms (e.g. loop closure only within a short window, or reject corrections larger than the odometry drift). Report "pose from the simulator" with every mapping number |
| R13 | Arm fold goal at hexapod spawn ends ABORTED (`goal_time_tolerance` exceeded ~1.0 s) in S2; SUCCEEDED in gurdy3's logs | **Cause found** (INC-2026-12-21-02): at the 4 ms step the arm joints chatter and never satisfy stopped_velocity_tolerance; 4/4 SUCCEEDED at 1 ms. User 2026-12-21: the arm runs only at 1 ms (§12.15) |
| R15 | **PX4 shares the CPU in SITL.** In simulation PX4 runs as a process on the same host CPU as Gazebo, the ROS nodes and YOLO inference; under YOLO load PX4 missed IMU samples (gaps 20-44 ms) and its vertical-speed estimate went wrong by 0.07-0.27 m/s, giving touchdowns of 0.356 / 0.397 m/s (> 0.3) when it hit in the last ~0.3 m (results 2026-12-21_s5c §5.16) | Honest limit: this load coupling is a SITL artefact; on real hardware PX4 runs on its own flight controller and its IMU loop does not share a CPU with perception. Every SITL drone run reports IMU gaps per minute and EKF time_slip growth (`scripts/ulog_imu_gaps.py`); fixes behind flags `detector_low_priority`, `detector_stop_on_return` (default OFF). **2026-12-21 (user): `detector_stop_on_return` ON in every later run incl. held-out (§12.20); protective, cause partly open; the search-phase IMU gaps remain an open limit.** Touchdown limit 0.3 m/s unchanged |
| R16 | **OPEN BUG: explorer gives up beside an open door.** Gazebo dev 2026-12-23: d6 (room D not reached, stopped by door C-D) and d02_absent 060129 (stopped in room A by door A-B, rooms B-D unreached) ended SEARCH_INCOMPLETE with "no reachable goal" while frontiers lay just past the door and no person / hexapod margin blocked it (search_blocked_reason: "no blocking margin found"); also seen once on 2026-12-22 (d2). Cause NOT found (suspect: the door-edge portal is not built or not planned through at that moment). | reported honestly as SEARCH_INCOMPLETE (never NOT_FOUND); explorer snapshots saved in explore.json for offline replay |

## 12. User decisions (2026-12-18)
1. PX4 **v1.17.0** (px4_msgs `release/1.17`).
2. Copy gurdy3's `det_v32_s.onnx` and record its sha256 in `docs/provenance.md`.
   - Keep it git-ignored and never commit it (Ultralytics / AGPL).
   - Run it through onnxruntime with our own decoder, with no `ultralytics` package at runtime.
   - Retraining only on Vast.
3. Teleport walking for tests that are not about walking; the drone lands before the hexapod walks. Whether the held-out runs use real walking is decided after S2's RTF measurement, and written here before the held-out suite is committed.
4. Drone–hexapod distance 1.5 m (`config/safety.yaml: uav_ugv_min_distance_m`).
5. Held-out suites are written by an independent author from the format briefs, committed alone with sha256 pins. I never open them.
6. **Walking rule for the held-out mission runs** (user, 2026-12-18, fixed BEFORE the walking measurement):
   - Measurement (S2c): the hexapod walks with gurdy2's selected policy (`terrain_dr2_15M`) at 0.10 m/s for 30 s sim while the drone hovers with its camera on, in one container. RTF = sim s / wall s over the walking window (2 s samples on /clock).
   - If walking RTF mean >= 0.5: the held-out mission runs use **real walking**. If lower: **teleport walking**.
   - **Result (S2c, 2026-12-18, n = 1 run, `docs/results/2026-12-18_s2c_walking_rtf.md`):** walking RTF mean **0.418** (min 0.227, max 0.553, 35 samples) with 1 ms physics, drone hovering with its camera on. The hexapod walked 2.81 m in 30 s (0.094 m/s), no fall.
   - **Decision by the rule: 0.418 < 0.5 → the held-out mission runs use TELEPORT walking.** Real walking stays in the dev / S5 walking checks only.
   - Physics step: every world with the walking hexapod steps at **0.001 s** (INC-2026-12-18-11: at PX4's 0.004 s the policy does not walk). Standing RTF at 1 ms was also 0.42, so the step itself, not walking, sets the cost.
7. **S3 decisions** (user, 2026-12-20):
   - S3 is drone-only and runs at PX4's **4 ms** physics step.
   - Doorway check "too tight" = max lateral deviation > **0.07 m** from the door centreline, or **any contact**. If so: STOP and report before any world change.
   - **Open item before S5:** with teleport walking, check whether the held-out runs can use the 4 ms step. Arm grasp physics must be tested at 4 ms first.
8. **Door crossing in the held-out mission runs** (user, 2026-12-20):
   - The held-out mission runs use **`door_align_crossing` ON** (approach 1.2 m before the door on its centreline, align, cross at 0.25 m/s; `config/mission.yaml` door_*).
   - Evidence (GAZEBO, n = 1 each): run 1 without it, max off-centre **0.073 m** (B-C, over the 0.07 m limit); run 2 with it, **0.020 m** worst of 8 crossings, 0 contacts.
   - The flag's **default stays OFF** in `config/flags.yaml`. Making it default-on is the user's later decision.
9. **After S3 explore run 1** (user, 2026-12-20):
   - Find both open causes first from the saved run files, no new flight for that; log each root cause as an incident. Result: the room-D landing = no planner path home → silent land in place (INC-2026-12-20-08, partial: the map was not saved); PX4 not detecting the floor landing = NOT found (the deciding signals were not saved; `docs/results/2026-12-20_s3_explore_run1_causes.md`).
   - **Door centre from the live scan:** at the alignment point (1.2 m before the door) the two door edges are measured in the live lidar scan and the drone aligns on THAT centreline (`skyfetch_core/door_scan.py`). If both edges are not seen clearly, the door counts as not aligned.
   - **Never cross a door unaligned:** if alignment fails, hover and re-measure once; then try another route (the door is closed for the rest of the mission), else stop the mission and report (events `door_align_failed`, `mission_stopped`; result ABORTED; return to the pad if a path exists, else land in place with `no_path_home`). A door that cannot even be planned aligned is closed for that plan.
   - Tests first; then one exploration dev run under the GPU lock with `door_align_crossing` ON for that run; stop on any too-tight crossing or safety violation.
10. **After S3 explore run 3** (user, 2026-12-20):
    - Touchdown speed is a watch item (the 0.3 m/s limit is unchanged): measure the profile; if > 0.25 m/s, find the cause in the ulog before any held-out run. Run 3: 0.250 = MPC_LAND_SPEED.
    - The 0.055 m prop–wall gap in open space (room C, run 3) is a **near-miss**. Open-space planning keeps its clearance from the wall SURFACE (occupied cell edges) plus a tracking margin: `wall_surface_clearance_m` 0.53 = 0.38 half-span + 0.15 (cross-track p99 in run 3's ulog, n = 3037, max 0.216). Flag `surface_clearance_planning` (default OFF). Door throats keep the old clearance so doors stay plannable, and are flown in the door-crossing mode (test).
    - Explore run 4 under the GPU lock flies the INC-11 yaw fix with `door_align_crossing` ON (and `surface_clearance_planning` ON) for the run, same stop rules; report the minimum prop–wall gap everywhere, split into door zones and open space.
11. **After S3 explore run 4** (user, 2026-12-20): record SLAM map->odom over time, a map every 10 s and the SLAM debug log; diagnostic run 5 with the same code. If it confirms a wrong scan match: SLAM mapping-only (no scan matching / loop closure, pose from the external-vision source) behind a flag (`slam_mapping_only`, default OFF), tests first, then one more exploration dev run; write the limit honestly (R14). Otherwise stop and report. Run 5: confirmed (INC-2026-12-20-12).
12. **After S3 explore run 6** (user, 2026-12-20): option (c) for the zero door margin (INC-2026-12-20-13): each door is a passage edge from its approach point to its exit point, flown in the door-crossing mode; 0.53 m clearance everywhere else, **no reduced clearance** (flag `door_passage_edges`, default OFF; `skyfetch_core/door_graph.py`). Tested with run 6's map; then explore run 7.
13. **After S3 explore run 7** (user, 2026-12-20): the explorer never declares the search complete while known frontiers or unvisited rooms remain but are unreachable: explicit SEARCH_INCOMPLETE with the unreached rooms, never NOT_FOUND, so no false claim is possible (INC-2026-12-20-15; complete = no frontier inside the geofence and every room interior camera-seen >= 0.90). Door candidates outside the world / geofence are ignored. Then explore run 8, same four flags ON.
14. **S4 plan approved** (user, 2026-12-21): real RGB-D camera + det_v32_s (onnxruntime, our decoder copied from gurdy3 with provenance, no ultralytics); measure top-down recall and position error vs ground truth first (S4a rig, camera-only, set_pose); stop at the decision gate. Retraining only on Vast and only with the user's OK for the cost. The user chooses every S4+ dev object position (`tests/dev/s4_dev_v1.yaml`: purple small_box (5.3, 2.9) = S4b target, red mini_extinguisher (7.2, 3.2), yellow can (2.8, 2.6), lime mini_cone (6.8, 5.0), red mini_toolbox (2.8, 5.2), chair (3.2, 4.9)). Part B after A7 if the GPU lock is free: R13 arm fold + arm grasp at 4 ms (yellow can, red mini_extinguisher).
15. **S4 gate + Part B decisions** (user, 2026-12-21):
    - Detection: offline study on saved dev frames (second rig run saving every frame; lower threshold, 2x2 tiling, 0.8 m camera height), recall per class before / after.
    - Unseen obstacles: a depth-camera low-obstacle layer in the planning map (anything between the floor and the lidar plane, cf. gurdy3 low_obstacles), behind a flag, tests first (chair + anything taller than the drone's lowest point marked).
    - S4b: the red mini_extinguisher is dropped -> target + 4 distractors.
    - **Arm: runs only at the 1 ms physics step** (R13 option 1, no code change): at 4 ms the arm joints chatter and never settle (INC-2026-12-21-02). Any run that uses the arm (S5 grasp, held-out fetch) uses 1 ms; the held-out mission therefore cannot run the arm part at 4 ms.
    - Grasp: no full gurdy3 port; a plan for a minimal top-down grasp without MoveIt (analytic IK / direct joint goals, contact grip) is shown before building.
16. **After the S4 offline study** (user, 2026-12-21):
    - Approved: 2x2 tiling for the detector (dev-tuned on the S4 rig frames: small_box 5/26 -> 25/26 at conf 0.35) and the low-obstacle blocking height 0.55 m (cruise altitude - gear 0.25 - margin 0.2; lower things are recorded, not blocking).
    - **People avoidance never relies on the detector alone** (det_v32_s produced 2 false mannequin detections in 471 rig frames). The people rule (>= 1.5 m, never overhead) keeps its own input; a detector "mannequin" may only add caution, never remove it.
    - S5a plan approved (minimal top-down grasp, no MoveIt).
    - Next: S4b (drone mission with camera + detector + tiling, low-obstacle layer + four S3 flags, `tests/dev/s4b_dev_v1.yaml`), then S5a grasp dev runs (`tests/dev/s5a_dev_v1.yaml`, n = 5 per object per mode), stop at the gate; stop on any safety violation.
17. **After S4b / S5a** (user, 2026-12-21):
    - Grasp: option (a), gurdy3's wrist-camera visual servo, minimal port (wrist camera + visual_servo + what it needs, no MoveIt); plan first; then re-measure mode B (2 cm) and the drone's real error (~7 cm).
    - Offboard stream: fly the detector-thread fix, find the older gap cause (INC-2026-12-21-04: planning in the control thread; StreamGuard), report the max setpoint gap in OFFBOARD per run (`scripts/ulog_gaps.py`).
    - Detections inside the drone pad / hexapod home zone (+0.15 m) are ignored (no object can be there by the placement rules); the asked class + colour + 3 hits rule stays; false detections reported per run (`python -m skyfetch_core.s4b_report <run dir>`).
    - Chair test with the user's positions (chair (1.6, 2.4), red mini_toolbox (2.8, 5.2)): FOUND 0.024 m, backrest clearance 0.567 m.
18. **S5c plan approved** (user, 2026-12-21): full fetch chain, dev scenarios with the user's positions (`tests/dev/s5c_dev_v1.yaml`: d1 yellow can (2.8, 2.6); d2 red mini_extinguisher (6.0, 2.9); d3 purple small_box (5.3, 2.9) + yellow can (2.8, 2.6) distractor; d4 ask chair (3.2, 4.9) -> REFUSED). New flag `ugv_fetch_chain` (default OFF).
    - **Phase split = the procedure the held-out mission runs will use** (user, 2026-12-21, written before any S5c run):
      1. **Drone phase** at PX4's **4 ms** physics step: the drone mission as in S4 (camera + det_v32_s + tiling, low-obstacle layer, the four S3 flags), ending landed + disarmed on the pad. The hexapod stands at home (static), so the uav_ugv rule is checked against it.
      2. **Handoff file**: the drone's result (FOUND / NOT_FOUND / SEARCH_INCOMPLETE / REFUSED), its target ESTIMATE (x, y, class, colour), its saved occupancy map, and the drone's final pose. Nothing from the simulator's ground truth about objects goes to the robots.
      3. **Hexapod phase** at the **1 ms** step (arm, §12.15): a fresh world with the same static world; objects and the drone respawned at the poses Gazebo reports at the END of the drone phase (the world state is carried over, not the robots' knowledge). Only if the drone phase reported FOUND. The hexapod gets only the handoff file: it plans on the drone's map, teleport-walks (§12.6), servos with its wrist camera, grasps, carries home, puts down.
      4. **Scoring** from Gazebo ground truth at the end of the hexapod phase (brief §6); sim time = drone phase + hexapod phase (2400 s cap); RAM / RTF / wall time per phase.
    - Held object during teleport steps: small steps with physics between them; object-vs-gripper slip measured every step; a drop is a failure, the object is never re-attached or teleported.
    - uav_ugv 1.5 m: the hexapod moves only after the drone has landed and disarmed; the distance is logged while the drone is armed.
    - **Readiness item before S7** (user, 2026-12-21): every small class of the format brief (can, small_box, mini_cone, mini_extinguisher, mini_toolbox) needs a grasp zone + wrist view pose and an S5b-style dev check (n = 5 at 2 cm, n = 5 at 7 cm offsets). Dev positions (user): mini_cone lime (6.8, 5.0), mini_toolbox red (2.8, 5.2), small_box purple (5.3, 2.9). small_box now (for d3); mini_cone and mini_toolbox after S5c. Status: can + mini_extinguisher done (S5b).
19. **Carry leg = real walking** (user, 2026-12-21, after the S5c carry-slip probe; written before the S5c reruns):
    - **Held-out procedure (hexapod phase):** the approach to the object stays TELEPORT walking (§12.6); the **carry home walks for real** with gurdy2's `terrain_dr2_15M` policy (copied, provenance.md) at the 1 ms step, path-following on the drone's map (pose from the simulator, as for the drone, R14), commanded speed <= `safety.yaml payload.ugv_carry_max_mps` (0.08 m/s, unchanged).
    - **Measured reason:** teleport-carrying a held object does not work in Gazebo: the object lags the gripper by about one step per teleport and falls out after ~2 cm at 0.5-5 cm steps (S5c probe runs 1-2, `docs/results/2026-12-21_s5c_fetch_chain.md`); the first cause, a 7.5 mm body lift per teleport, was fixed (INC-2026-12-21-05) and the drop remained. d1 chain run: dropped after 3 carry steps.
    - Measured in every carry walk: slip and tilt of the object in the gripper (ground truth, report only), walking speed, RTF.
    - **The object is never locked, attached or teleported** (option 2 ruled out by the user).
    - **FETCHED only on the robot's own evidence** (no ground truth): a wrist-camera drop check after the carry and before the put-down, and a wrist-camera look after the put-down that finds the object on the floor where it was put. Otherwise the hexapod reports a failure (FAILED_DROPPED / FAILED_UNCONFIRMED).
    - Then: rerun d1, then d2 and d3 (GAZEBO, n = 1 each, dev); then the mini_cone and mini_toolbox grasp checks (S7 readiness). Stop on any safety violation.
20. **After runs C, the protective-fix runs and the S7 checks** (user, 2026-12-21; written before the runs it governs):
    - **Toolbox partial view:** re-view first, then refuse. If the handle is cut by the image border (partial) or the
      confidence is < 0.5, the arm moves to a pose aimed at the object the servo measured (`toolbox_yaw.review_q`:
      the highest reachable wrist pose whose optical axis meets the handle-top plane within 2 cm of it, table
      `config/review_poses.json` from `scripts/review_pose_table.py`) and reads again. Still partial or unsure ->
      FAILED_YAW_UNKNOWN (no grasp). **A partial view never passes**, whatever its confidence (Gazebo B3: 14.75 deg
      at confidence 0.5). Inside flag `ugv_wrist_yaw`.
    - **Held check per class** (flag `held_check_per_class`, default OFF): both finger joints within 3 mm of the
      object's known half-width at the grasp height AND a per-class wrist-view rule, tuned on dev frames only
      (walk probes: can, mini_extinguisher, mini_cone). small_box uses the can/extinguisher view rule (no held frames
      of its own); mini_toolbox has no view rule yet (fingers only; said in every report).
    - **`detector_stop_on_return` is ON for every later run, including held-out** (its default in `config/flags.yaml`
      stays OFF; the run scripts force it on). Reason: with it the return/landing phase had IMU gaps at the
      camera-off level and touchdowns 0.248 / 0.246 m/s (n = 2). It is a **protective fix, the cause is only partly
      found** (gaps come with YOLO inference; not confirmed by the pre-set rule). **Open limit (R15): the
      search-phase IMU gaps remain** (9.5-14.7 per minute > 12 ms in the fix runs), so PX4's speed estimate can
      still jump in flight during the search; every run reports IMU gaps per minute per phase.
    - **Held-out procedure (drone + hexapod):** `scripts/s5c_chain.sh` (phase split §12.18) with, forced on for the
      run: drone `yolo_detector` (+ 2x2 tiling), `low_obstacle_layer`, `door_align_crossing`,
      `surface_clearance_planning`, `slam_mapping_only`, `door_passage_edges`, `vision_heading_detections`,
      `yaw_rate_cap`, `detector_stop_on_return`; hexapod `ugv_fetch_chain`, `ugv_door_crossing`, `ugv_wrist_yaw`,
      `held_check_per_class`, carry_mode walk. Full list and the config freeze: `docs/s7_readiness.md`.
    - Then full-chain dev runs with the user's positions: lime mini_cone (6.8, 5.0), red mini_toolbox (2.8, 5.2)
      (`tests/dev/s5c_dev_v2.yaml`), then an S7 readiness review (not S7 itself) shown to the user.
21. **After d5 (hexapod routed through an unmapped wall; INC-2026-12-22-01)** (user, 2026-12-22):
    - Option (b): flag `explore_until_hexapod_path` (default OFF): after the confirmation the drone returns only
      when its own map has a known-free hexapod route home -> target (the hexapod's planner, unknown blocked, door
      routes); otherwise it keeps exploring; when the budget ends it returns anyway and reports FOUND (never
      NOT_FOUND). The check runs off the control thread (worker; 0.3-0.8 s of planning on the host).
    - Hexapod safety layer, map-independent: flag `ugv_lidar_stop_guard` (default OFF): the walk stops for good if the
      hexapod's own lidar sees >= 2 beams within footprint 0.34 + margin 0.10 m ahead in the direction of travel
      (thresholds `config/safety.yaml ugv_lidar_guard`; returns < 0.30 m are its own arm / carried object); no scan or
      a scan older than 0.3 s = no motion. Checked on the carry walk (20 Hz) and before every teleport step.
      Result FAILED_LIDAR_STOP (no false claim).
    - Flag `ugv_unknown_blocked` (default OFF): unknown cells are walls for the hexapod, with the same clearance.
    - All three are forced on in `scripts/s5c_chain.sh` (dev and held-out procedure §12.20).
    - S7 build: object models for every class and colour in the brief, the large objects and the mannequin,
      independent of the held-out suites. **No program reads `heldout/` again before S7, not even to count.** Then a
      plan (Gazebo safety harness, quiet mode, freeze check) shown before building.
22. **Keep-out after the uav_ugv violation (INC-2026-12-22-02)** (user, 2026-12-22): planner margin around people and
    the hexapod **0.30 m** (`config/safety.yaml keepout.planner_margin_m`, pinned); flag `keepout_exact_check`
    (default OFF, forced on in `s5c_chain.sh`): every carrot setpoint and the straight segment from the current
    position to it checked at 1.5 + 0.30 m exactly, planner discs one grid cell larger. The 1.5 m rule is unchanged.
    Honest consequence: requests for points 1.5-1.8 m from a person or the hexapod are refused (over-refusal band;
    1.5-1.65 m before). Then rerun d5 and d6.
    - Harness decisions: restart PX4 for every safety case; battery injected where PX4 itself reads it (its simulated
      battery parameters or the battery topic PX4 consumes), never a fake value inside our mission code, labelled
      honestly; people dev run: mannequin (7.0, 5.0), target purple small_box (5.3, 2.9), all S4 flags on. Then build
      the harness, quiet mode and freeze check as planned.
23. **Known limit for S7 (user 2026-12-22): swinging carry of tall objects.** The cone and the extinguisher hang from
    two pad contacts above their centre of mass and swing at ~2 Hz, close to the gait (pendulum 1.87-2.08 Hz for every
    grasp height on the cone; slower carry did not help); long carries can drop them (d5 cone, a d2 extinguisher
    rerun). Drops are always reported honestly (FAILED_DROPPED; the fingers-first held check missed 0 of 44 real
    drops), never a false FETCHED. CPU split (flag sim_cpu_pinning) OFF (INC-2026-12-22-13); EKF2 baro off + vision
    noise 0.02 and the landing rate guard stay.
24. **Put-down tip-over is part of the swing limit (user 2026-12-23, option c).** The same in-grip swing can still be
    going when the carry ends: in S7 m01 run 2 a can (tilt 0.573 rad at the last walk row) was put down while swinging
    and tipped onto its side; it is reported as delivered but not resting upright (scored FAIL). No robot-side swing
    signal was found: the wrist-camera blank-region signal (`put_down_settle`, default OFF, code kept) is blind in
    Gazebo (saturated for the can, "settled" at a true tilt of 0.07-0.12 rad); joint states were not judged.
    Open bug R16 (explorer "no reachable goal" beside an open door) is documented, not fixed.
25. **README demo film on a rented Vast box (user 2027-01-01).** One DEV run of d1 (never a held-out / regression
    suite), recorded from Gazebo's own render by a render-only follow camera (flags `demo_film`, `demo_detector_frames`,
    `box_native_exec`, default OFF; `tools/demo_film/`). **Named exception to rule 4's ≤ 320x240: the film camera only
    renders 1280x720** (every robot sensor unchanged). Set up on the box from public `ros:jazzy-ros-base` (no 14 GB image
    push); hard limit $1.20 (box self-destroy clock + credit guard); results and frames copied home every minute, the
    box deleted only after everything is home and checked (or when the limit forces it). The approach to the object is
    teleport steps (§12.19) and the film says so on screen; only the carry walks. The film is a chosen dev success,
    every try is listed in its results note; it is not an exam result.
