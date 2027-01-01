# CLAUDE.md — SkyFetch

Read this first in every session. Keep it up to date when decisions change.

## What this is
SkyFetch is an air-ground robot team that runs in simulation only:
- A PX4 drone (x500) takes off, explores an indoor world, builds a map, and finds a target object with its camera (YOLO).
- It sends the object's location to the ground robot, the Gurdy hexapod with its arm.
- The hexapod walks there with Nav2, picks the object up and brings it back.
- The drone lands on its pad.

Design, interfaces, the stage list and the test plan are in **docs/design.md**.

## The user
- Final-year B.Tech AI & Data Science student. Comfortable with Python and ROS 2 (Gurdy 2.0-4.0). **New to PX4.**
- When a new concept comes up (PX4, uXRCE-DDS, offboard, NED, EKF2, ...), explain it in **1-3 simple sentences with an example**.
  - Example: "Offboard mode = PX4 flies the setpoints our ROS node streams; if the stream stops for more than about 0.5 s, PX4 leaves offboard and runs its failsafe."

## Machine / environment
- Windows 11 + WSL2 Ubuntu + Docker Desktop.
- WSL is capped at **8 GB RAM + 8 GB swap**. 12 logical CPUs.
- GPU: RTX 4050 Laptop with 6 GB VRAM, used through WSLg / d3d12.
- Other projects share this machine: gurdy2, gurdy3, gurdy4, humanoid, and more.

## Reference projects (READ-ONLY)
`~/projects/gurdy2` (hexapod, RL walking policy, Nav2, SLAM, frontier explorer), `~/projects/gurdy3` (arm, fetch skills, YOLO detectors), `~/projects/gurdy4` (flight ideas, safety brain, landing work).
- **Never** edit them, build in them, or run their scripts. Read only committed files (`git -C ~/projects/gurdyN show HEAD:path`).
- To reuse a file, copy it into this repo. Record its origin (project, path and commit) in `docs/provenance.md`.

## Project rules (user, 2026-12-18)
1. **Held-out tests**
   - Commit them before the code they judge, and never tune on them.
   - Dev runs: 1 run on a small dev set.
   - Held-out: 3 runs at the end. Report the mean, the range, and every failure with its root cause.
   - A held-out suite that has been run becomes a regression suite. It is never held-out again.
   - **Held-out suites are written by an independent author, never by Claude**, from `docs/heldout_mission_format.md` / `docs/heldout_safety_format.md`.
     - The author commits each suite **alone** (only `heldout/` files in that commit), with its sha256 in `heldout/PINS.sha256`.
     - Claude **never opens** files in `heldout/`. Only programs read them, and those print ids, hashes, scores and failures, never the scenarios.
2. **Flags.** Every new feature sits behind a **default-off flag** in `config/flags.yaml`, and a test enforces it.
   - Format: `name: false  # what it does / what off means`.
   - A default-on flag needs the user's decision written in its comment ("ON BY DEFAULT: ...") and an entry in the test's allow-list.
3. **One heavy job at a time, across ALL projects.**
   - Take `~/projects/.gpu_lock` for the **whole** run, using `scripts/gpu_lock.sh`. It must stay an **identical** copy of the shared script (GPU_LOCK_VERSION; a test compares it).
   - Run it as `scripts/gpu_lock.sh run skyfetch:<what> -- CMD`, or `source scripts/gpu_lock.sh && gpu_lock_acquire skyfetch:<what>`.
   - An empty `docker ps` is NOT a free machine: check `scripts/gpu_lock.sh status`.
   - RAM: WSL has 8 GB, so run one heavy workload at a time. **Measure RAM** (per container and WSL total) in every Gazebo run and report it.
4. **Mocks first, Gazebo only for physics.**
   - Mocks run in seconds. Gazebo is only for checks that need physics.
   - Reset the world instead of relaunching it.
   - Turn cameras on only when needed, at small resolution (≤ 320x240).
     - Named exception (user 2027-01-01): the README film camera (`demo_film`, render-only) at 1280x720 (design.md §12.25).
   - Use teleport (set_pose) when walking or flying is not what the test is about.
5. **Safety rules are never relaxed to pass a test.**
   - Geofence and altitude cap.
   - No flying near people: horizontal distance ≥ 1.5 m, never over a person.
   - E-stop in the air = **land** (never a motor cut). Motors stop only on the ground.
   - Drone payload limit (the drone carries no payload in the baseline mission).
   - Thresholds live only in `config/safety.yaml`.
6. **Honest limits.**
   - Report only measured numbers, with their n.
   - Say what was not run, e.g. "NOT RUN in Gazebo".
   - A mock pass is not a physics pass.
   - Never invent or estimate a number and present it as a result.
7. **Incident log** `docs/incidents/incidents.jsonl`: whenever a root cause is found, append a record in the same commit as the fix. Format: `docs/incidents/README.md`; a test checks it. Hypotheses go in `docs/results/`, not in the log.
8. **Docker**
   - Reuse the existing `gurdy2/*` images, or derived images built `FROM` them (e.g. `skyfetch/px4:jazzy FROM gurdy2/ros:jazzy`).
   - **Never** rebuild or delete base images.
   - **No `docker prune`** of any kind.
9. **Processes.**
   - No `pkill`, `killall` or broad kills.
   - Stop only exact PIDs that you started, after checking them with `ps -o pid,cmd -p PID`.
   - Never touch other projects' processes or containers, or the GPU lock holder. If unsure whose a process is, ask.
10. **Secrets and git.**
    - Secrets come only from env vars (`.env.example` lists the names; `.env` is gitignored).
    - Remote (later): github.com/mrsssok2/skyfetch.
    - Commit locally; **push only when the user asks**.
11. **Small steps.**
    - Show the plan for each stage (S0-S7 in docs/design.md) and wait for approval before building it.
    - Report at the end of each stage: what was done, measured numbers, what was NOT run, and what is next.

## Detector weights
- `models/detector/det_v32_s.onnx` is copied from gurdy3 (sha256 in `docs/provenance.md`).
- It is **git-ignored and never committed** (Ultralytics / AGPL).
- It runs through onnxruntime with our own decoder, with no `ultralytics` package at runtime.
- Any retraining happens only on Vast, never on the laptop.

## Status
- 2026-12-18 Step 1 done: research + CLAUDE.md + docs/design.md, plan approved. User decisions: design.md §12 (PX4 v1.17.0, uav–ugv 1.5 m, teleport walk + phase split for non-walking tests, independent held-out author).
- 2026-12-18 S0 done (host only, no Docker / Gazebo / GPU):
  - `config/flags.yaml` (empty) + `tests/test_flags.py`.
  - `config/safety.yaml` with every value pinned (`tests/test_safety_config.py`).
  - `config/px4_params.yaml` (v1.17.0, NOT yet tried in SITL).
  - `scripts/gpu_lock.sh`, a byte-identical copy (`tests/test_gpu_lock.py`, private lock in tests).
  - Incident log + format test.
  - `docs/provenance.md` (detector sha256).
  - Held-out format briefs + `heldout/PINS.sha256` + `tests/test_heldout_pins.py`, and the checker `scripts/check_heldout.py` (prints rule + id only).
  - `skyfetch_core/world_spec.py` (the world layout of design.md §9.1).
  - 35 host tests pass.
- 2026-12-18 held-out suites committed by the independent author: mission_v1 (0e925e2), safety_v1 (6f535d5). Pin tests pass. Never opened by Claude.
- 2026-12-18 S1 done (MOCK only, no Docker / Gazebo / GPU; `docs/results/2026-12-18_s1_mock_dev.md`):
  - `skyfetch_core`: frames, safety filter, PX4 mock, flight sequencer, planner, explorer, camera + locator, mission, ugv_fetch, scoring. `skyfetch_mock` + `scripts/run_mock.py`.
  - Mission dev 3/3; safety dev 13/14. s12 fails on brief v1 scoring: a teleported person counts with no grace (R12).
  - Flag `ugv_local_search` (default off).
  - 81 host tests in ~12 s.
  - INC-2026-12-18-01: grasp attempts were counted twice.
  - User decisions 2026-12-18:
    - (1) Safety brief v1 and its scoring stay unchanged. The grace window + MOVED_AWAY idea is only a v2 proposal (`docs/proposals/safety_brief_v2_grace.md`). v1 failures are reported honestly, with their root cause.
    - (2) Doors stay as in the frozen world. **S3 first measures position hold in a doorway** (margin, max deviation, any contact). If it is too tight: STOP and tell the user before changing the world.
  - Next: S2 plan (Docker + PX4 SITL smoke + RAM/RTF), shown before building.
- 2026-12-18 S2 done (GAZEBO + PX4 SITL v1.17.0 headless, n=1 clean run per config; `docs/results/2026-12-18_s2_sitl_smoke.md`):
  - Image `skyfetch/px4:jazzy-v1.17.0` FROM gurdy2/ros:jazzy (PX4 from source, XRCE agent 2.4.3, px4_msgs release/1.17); base id unchanged.
  - `scripts/s2_smoke.sh {drone|drone_hexapod|drone_hexapod_cam}`: one container, under the lock. PX4 standalone needs `gz_env.sh` for the gz server and `px4 -d`.
  - First flight (takeoff 1 m, hover 10 s, PX4 land, auto-disarm) PASS in all 3 configs; RTF ~1.0; WSL used peak <= 2.0 GB; camera = our `sim/models/x500_skyfetch_cam` (320x240 RGB-D, 5 Hz, d3d12 GPU).
  - Hexapod (gurdy3 copy, provenance.md) only STANDS; walking RTF NOT measured. Arm fold goal ABORTED at spawn: root cause open (check before S5).
  - INC-2026-12-18-02..08; code fix: `Flight.hold()` keeps the commanded altitude (test_flight_hold.py). 83 host tests.
  - User 2026-12-18: walking rule fixed before measuring (design.md §12.6: walking RTF >= 0.5 -> held-out uses real walking, else teleport). Open item before S5: arm fold ABORTED at spawn (design.md R13), not investigated now.
- 2026-12-18 S2c done (GAZEBO, n=1 valid run; `docs/results/2026-12-18_s2c_walking_rtf.md`):
  - Hexapod walks with gurdy2's `terrain_dr2_15M` (gurdy3 policy_node, copied; model git-ignored) while the drone hovers with its camera: 2.81 m in 30 s (-5.8 %), 0 falls; drone PASS.
  - **Walking RTF 0.418 < 0.5 → held-out mission runs use TELEPORT walking** (design.md §12.6, rule fixed before the run).
  - The hexapod needs **1 ms physics** (`sim/worlds/default_1ms.sdf`); at PX4's 4 ms it does not walk (INC-11). Standing RTF at 1 ms is also 0.42.
  - Hexapod with sensors:=true in PX4's world: strip its own Sensors/Imu plugins (`world_systems:=true`, INC-09).
  - User 2026-12-20: S3 plan approved. S3 = drone-only at 4 ms; doorway too tight = > 0.07 m off the centreline or any contact (STOP before any world change). Before S5: can held-out (teleport walking) use 4 ms? Test arm grasp at 4 ms first (design.md §12.7).
- 2026-12-20 S3 STOPPED at step 1 (GAZEBO, n=1 valid run; `docs/results/2026-12-20_s3_doorway.md`):
  - Built: `sim/gen_world.py` → `sim/worlds/skyfetch_lab.sdf` (tested vs world_spec), drone `x500_skyfetch_lidar` (lidar + GT odom), `skyfetch_uav/ev_bridge` (EV from GT, EKF2_EV_CTRL 11), `mission_node` (NOT run yet), `scripts/s3_run.sh`, `scripts/s3_doorway.py`.
  - PX4 params: set at start AND re-applied after start with read-back (x500 airframe set-default overrides startup values: INC-2026-12-20-02). Px4Ros/EV send timestamp 0 (PX4 stamps on arrival).
  - EV axis check PASS (PX4 vs GT ≤ 0.002 m, signs OK).
  - **Doorway: B-C max lateral 0.073 m > 0.07 → TOO TIGHT by the rule**; max happens ~0.6 m before the wall after the turn; inside the wall thickness ≤ 0.059 m; holds ≤ 0.056 m.
  - **Wall contact detection does NOT work** (positive-control probe gave 0 messages): cause open.
  - Waiting for the user's decision (results note: options a / b / c). Exploration NOT run.
- 2026-12-20 user decisions: 0.07 m rule unchanged everywhere (never loosen a limit after a result); option (b) change the flight, not the world; fix contact sensors first and prove them with an overlapping box.
- 2026-12-20 S3 doorway run 2 PASS (GAZEBO, n=1; `docs/results/2026-12-20_s3_doorway_run2.md`):
  - Contact sensors fixed (`<contact><topic>`, INC-2026-12-20-05); proven by `scripts/s3_contact_probe.sh` (floor 0 / wall 1497 lines) and again after the flight (957).
  - `skyfetch_core/doors.py`: door found in the map as a < 1.4 m gap; approach 1.2 m before on the centreline, align ≤ 0.04 m (max 5 s), cross at 0.25 m/s, exit 1.2 m past. Flag `door_align_crossing` (default OFF; the run forced it on).
  - All 4 doors × 2 directions: max off-centre 0.012-0.020 m, min prop-wall gap 0.113 m, 0 contacts. RTF 0.997, WSL peak 2253 MB.
  - NOT tested: door detection on a real SLAM map. Exploration NOT run. 101 host tests.
- 2026-12-20 user: held-out mission runs use `door_align_crossing` ON (design.md §12.8); its default stays OFF (user's later decision).
- 2026-12-20 S3 explore run 1 STOPPED (GAZEBO, n=1, flag ON for the run; `docs/results/2026-12-20_s3_explore_run1.md`):
  - Too tight: C-D D->C 0.21 m off-centre, prop gap 0.021 m (one door detected twice -> unaligned back-crossing, INC-07, fixed + tested, NOT re-flown). Aligned crossings 0.024-0.057 m. 0 contacts (probe 972). No never-event.
  - Map: free known 79.2 %, walls 50.3 %; rooms A 91 / B 96 / C 45 / D 84 %. Doors found on the lidar map: lateral error 0.02-0.07 m.
  - Landed in room D (4.67 m from pad), PX4 never detected the floor landing: both root causes open. RTF 0.999, WSL peak 2464 MB.
  - slam_toolbox is a lifecycle node: s3_run.sh activates it (INC-06). Node saves both maps now. 108 host tests.
- 2026-12-20 user: run-1 causes from saved files first; door centre from the live lidar scan at the alignment point (unclear edges = not aligned); never cross unaligned (hover, re-measure once, another route or stop + report) (design.md §12.9).
- 2026-12-20 S3 explore run 2 STOPPED (GAZEBO, n=1, flag ON; `docs/results/2026-12-20_s3_explore_run2.md`): drone flew into door D-A without stopping at the alignment point (zone off-centre 0.0955 m, gap 0.111 m, 0 contacts, not crossed; INC-10 fixed + tested, NOT re-flown); measurement failed twice → mission stopped, landed in the doorway. PX4 floor-landing cause FOUND in the ulog: our hover setpoints during AUTO_LAND (INC-09, fixed). Room-D landing of run 1 = no path home (INC-08). 0 crossings, so the live-scan centreline is NOT tested in Gazebo. 130 host tests.

- 2026-12-20 user: touchdown watch item (0.3 m/s limit unchanged): measure the profile; if > 0.25 m/s, find the cause in the ulog before any held-out run.
- 2026-12-20 S3 explore run 3 STOPPED by the rule (GAZEBO, n=1, flag ON; `docs/results/2026-12-20_s3_explore_run3.md`): mission complete (all rooms ~95 %, NOT_FOUND, landed + disarmed 0.033 m from the pad). 11 crossings, all scan-measured + aligned; live-scan door centre lateral error 0.001-0.027 m (map 0.02-0.08). B-C C->B 0.0928 m too tight: 135 deg yaw step at the start of the crossing (INC-11, fixed + tested, NOT re-flown); others 0.020-0.052 m. 0 contacts. Touchdown 0.250 m/s = MPC_LAND_SPEED (not > 0.25). Prop-wall gap 0.055 m along a room wall (not a door): open. 131 host tests.

- 2026-12-20 user: the 0.055 m open-space prop-wall gap is a near-miss -> open-space planning keeps 0.53 m from the wall SURFACE (flag `surface_clearance_planning`, default OFF; doors keep the old clearance, test) (design.md §12.10).
- 2026-12-20 S3 explore run 4 STOPPED (GAZEBO, n=1, door_align_crossing + surface_clearance_planning ON; `docs/results/2026-12-20_s3_explore_run4.md`): 3 crossings 0.014-0.028 m (B-C C->B 0.028, INC-11 fix works), 0 contacts; open-space min prop-wall gap 0.183 m (run 3: 0.055). **SLAM map corrupted** (phantom walls in room B, 744 false cells) -> no_path_home -> landed in room B 4.31 m from the pad; room C 61 %. SLAM cause NOT found (not saved; hypothesis: wrong scan match / loop closure). Touchdown 0.249 m/s. 141 host tests.

- 2026-12-20 user: record SLAM map->odom, maps every 10 s, SLAM debug; diagnostic run 5; if a wrong scan match is confirmed -> SLAM mapping-only behind a flag + one more dev run, limit written honestly (design.md §12.11, R14).
- 2026-12-20 S3 explore run 5 (GAZEBO, n=1, diagnostic): flight complete (search NOT complete: room C 63.5 %, false NOT_FOUND, INC-15), pad 0.034 m, 4 crossings 0.009-0.029 m, 0 contacts. **SLAM cause CONFIRMED (INC-12):** loop closure matched room B to identical room A (map->odom jump -4.0 m at ~177 s) + scan matching drift up to 0.49 m / 7.4 deg with exact odometry. Fix: flag `slam_mapping_only` (default OFF; no scan matching / loop closure; s3_run.sh refuses to fly unless slam_toolbox confirms). Limit: pose from the simulator (real drone needs VIO). Touchdown 0.251 = MPC_LAND_SPEED + 0.001 tracking (ulog). Room C ~62 % in runs 4-5: open. 149 host tests.

- 2026-12-20 S3 explore run 6 STOPPED (GAZEBO, n=1, door_align + surface_clearance + slam_mapping_only ON; `docs/results/2026-12-20_s3_explore_run6.md`): SLAM fix works (map->odom 0.000 m / 0 deg, false cells 260). New cause: doors A-B and B-C closed for planning: 0.1 m any-occupied downsampling + one extra jamb cell -> 0.8 m opening, cell centres exactly 0.45 m = wall_clearance_m -> no_path_home, landed in room B 4.82 m from the pad. Needs the user's decision (door margin). 149 host tests.

- 2026-12-20 user: option c (design.md §12.12): doors = passage edges approach -> exit in the door-crossing mode, 0.53 m clearance everywhere else, no reduced clearance; flag `door_passage_edges` (default OFF), INC-13 logged with the fix. Mock dev 3/3 with all flags (d02: 6 crossings measured + aligned). 162 host tests. Explore run 7 next.

- 2026-12-20 S3 explore run 7 STOPPED (GAZEBO, n=1, all four flags ON; `docs/results/2026-12-20_s3_explore_run7.md`): D-A crossed through its door edge 0.0094 m, 0 contacts; then LOOK drift put the planning start inside the 0.53 m band (gap 0.145) -> explorer "done" + no_path_home, landed 3.70 m from the pad (room D, beside D-A). INC-14 fixed + tested (straight escape to the nearest passable cell <= 0.3 m, never through a wall), NOT flown. 165 host tests.

- 2026-12-20 user (design.md §12.13): no NOT_FOUND unless the search is complete -> SEARCH_INCOMPLETE + unreached rooms (INC-15: runs 4-7 claimed NOT_FOUND with room C 53-63 %; run 5 corrected); doors outside the geofence ignored. 171 host tests. Explore run 8 next.

- 2026-12-20 S3 explore run 8 COMPLETE (GAZEBO, n=1, all four flags ON; `docs/results/2026-12-20_s3_explore_run8.md`): search complete (0 frontiers, no unreached room), NOT_FOUND (correct), pad 0.030 m, PX4 landing detected. 8 crossings via door edges, all live-scan measured + aligned, 0.006-0.030 m off-centre, live-scan lateral 0.005-0.027 m, 0 contacts; open-space min gap 0.175 m, door 0.090; map free 96.0 % / walls 80.2 %; SLAM 0.000 m; touchdown 0.250; RTF 1.000; WSL peak 2371 MB. NOT tested: B-C via door edge, SEARCH_INCOMPLETE in Gazebo, escape (not logged).

- 2026-12-21 S3 room-C target run (GAZEBO, n=1, four flags ON; `docs/results/2026-12-21_s3_room_c_target.md`): user's dev target yellow mini_toolbox (5.2, 7.2) (placement checker OK), geometric camera (no YOLO). FOUND reported correctly: first seen 124.5 s from room D through door C-D, confirmed 125.55 s, estimate error 0.020 m; pad 0.027 m; 2 crossings 0.018 m; 0 contacts. Mock found INC-2026-12-21-01 first (target confirmed mid-door -> no path home; fixed: confirm at the exit point; not exercised in Gazebo). 179 host tests.

- **2026-12-21 S3 CLOSED (user).** Done criteria (design.md §10) met by explore run 8: full coverage of the dev world (search complete, free known 96.0 %), 0 safety violations, landing error measured (0.030 m); room-C run adds a correct FOUND (estimate error 0.020 m). Caveats carried forward:
  - n = 1 per result; pose from the simulator (real drone needs VIO, design.md R14); camera was geometric (no YOLO).
  - NOT flown in Gazebo: door B-C via its door edge, SEARCH_INCOMPLETE, deferred confirmation (INC-2026-12-21-01), the start escape (INC-14, not logged).
  - Flags `door_align_crossing`, `surface_clearance_planning`, `slam_mapping_only`, `door_passage_edges` stay default OFF; held-out needs them ON; default-on = the user's later decision.
  - Touchdown 0.250 m/s = MPC_LAND_SPEED (watch item, 0.3 m/s limit unchanged).
- 2026-12-21 user rule: for every S4+ dev run the USER chooses the dev object positions; ask for them when needed. Retraining only on Vast, only with the user's OK for the cost.

- 2026-12-21 S4 A1-A6 built (host + container checks, NOT flown): `skyfetch_core/detector.py` (gurdy3 copy), `colour.py` (hue vote per class), `perception.py` (box depth, image conversion, pose at image time), camera mount offset 0.12/0.05 m in the mission camera model, flag `yolo_detector` (default OFF) in mission_node, models `x500_skyfetch_lidar_cam` + `skyfetch_cam_rig`, gurdy3 object models + chair (provenance). Base image already has onnxruntime 1.20.1: 34.3 ms/frame median in the container (n=50), 148 MB; no derived image needed. 201 host tests.

- 2026-12-21 S4a rig (GAZEBO, camera-only rig, n=1; `docs/results/2026-12-21_s4a_rig.md`) — DECISION GATE: det_v32_s from 1.0 m, 239 frames: recall mini_toolbox 42/45, mini_cone 23/29, chair 32/45, can 10/22, mini_extinguisher 11/28, **small_box (S4b target) 5/26**; position error median 0.013-0.031 m for small objects (chair 0.295); colour 91/91; FP 0.347/frame (small classes 0.033); 37.4 ms/frame. Rig RTF 0.065 (cause not found). Open before S4b: chair (0.925 m) is below the lidar plane and above the drone's gear -> unseen obstacle; 5 distractors > brief's 4. Waiting for the user's decision.

- 2026-12-21 Part B step 10 (R13) cause FOUND (GAZEBO A/B, n=4 folds per step; `docs/results/2026-12-21_partb_arm_fold.md`): at the 4 ms step the arm joints chatter around the pose (sign flip every sample, up to 4.8 rad/s, within 0.03 rad) and never satisfy stopped_velocity_tolerance 0.05 -> 4/4 ABORTED; at 1 ms 4/4 SUCCEEDED. Fix = user's decision (arm at 1 ms only / effort PD / position gain); no incident until fixed. Step 11 (grasp) NOT started: needs a multi-thousand-line gurdy3 port -> own plan.

- 2026-12-21 S4 items 1+2 (`docs/results/2026-12-21_s4_offline_and_low_obstacles.md`): OFFLINE study on 471 saved rig frames: **2x2 tiling** at conf 0.35, 1.0 m: small_box 5/26 -> 25/26, can 10/21 -> 19/21, extinguisher 12/28 -> 27/28, cone 22/29 -> 27/29; FP/frame 0.42 -> 1.12 (small classes 0.07 -> 0.23, small_box 2); 211 ms/frame; 0.8 m no help; lower threshold alone weak. Low-obstacle layer (flag `low_obstacle_layer`, default OFF; MOCK only): records floor..lidar plane, blocks > 0.55 m (cruise - gear - margin); mock chair on path: off flies over (0.000 m), on 0.598 m + NOT_FOUND. INC-2026-12-21-02 (R13) logged: arm runs only at 1 ms (user). S4b drops the red mini_extinguisher. 214 host tests.

- 2026-12-21 S4b (GAZEBO, n=1, yolo_detector + tiling + low_obstacle_layer + four S3 flags ON; `docs/results/2026-12-21_s4b_mission.md`): **FOUND correct** (error 0.068 m), seen from room A through door A-B at 108.4 s, pad 0.054 m, 0 contacts, no safety stop. 45 detections: 14 true, 31 false (traffic_cone 20 on walls, can 5, small_box 4 = home marker + can confusion), none of the asked class+colour. Chair never approached (3.3 m): avoidance NOT exercised. **Offboard stream gaps up to 0.896 s (COM_OF_LOSS_T 1.0): detector in the control thread (INC-2026-12-21-03, worker-thread fix, NOT flown)**; an older gap source (<= 0.608 s in S3 run 8) is open.

- 2026-12-21 S5a grasp dev runs (GAZEBO, hexapod + arm, 1 ms, n=5 per object per mode; `docs/results/2026-12-21_s5a_grasp.md`) — GATE: top-down grasp (gurdy3 analytic IK copy, direct joint goals, -3 N contact grip) aimed at the TRUE position: can 5/5, mini_extinguisher 5/5; aimed 2 cm off (drone error): can 1/5, extinguisher 0/5 (2 knocked). Gripper 8 cm vs can 6.6 cm leaves ~0.7 cm. Waiting for the user's decision (wrist-camera servo / wider gripper / body-camera re-locate).

- 2026-12-21 user: (1) grasp = gurdy3 wrist-camera visual servo, plan first; (2) fly the detector-thread fix + find the older gap cause, report the max setpoint gap per run; (3) ignore detections in the pad / home zone, report false detections per run; (4) chair run.
- 2026-12-21 INC-2026-12-21-04: the older setpoint gaps (<= 0.608 s) = planning in the node's single thread (all 12 gaps of S3 run 8 at EXPLORE_PLAN ticks); StreamGuard re-sends the last control cycle (<= 1.5 s, heartbeat-only while landing).
- 2026-12-21 S4 chair run (GAZEBO, n=1, all six flags; `docs/results/2026-12-21_s4c_chair_run.md`): FOUND correct (0.024 m), pad 0.058 m, 0 contacts; chair backrest kept 0.567 m away (marked by the layer: 10 cells, h 0.92); deferred confirmation flew; **in offboard: max heartbeat gap 0.16 s, setpoint 0.28 s, 0 gaps > 0.3 s** (fixes work; control thread still stalls up to 0.601 s, bridged). 260 detections, 208 false (none of the asked class + colour).

- 2026-12-21 StreamGuard never repeats a velocity (zero-velocity hold; user, tested).
- 2026-12-21 S5b visual servo (GAZEBO, hexapod + arm, 1 ms, wrist RGB-D, n=5 per object per mode; `docs/results/2026-12-21_s5b_visual_servo.md`) — GATE: gurdy3 visual_servo / object3d / low_obstacles (unchanged copies) with our zones + searched view poses: **can 5/5 + 5/5, mini_extinguisher 5/5 + 5/5 at 2 cm and 7 cm offsets** (S5a without servo: 1/10 at 2 cm); servo estimate <= 4.2 mm from the truth; 0-2 teleport steps; RTF 0.386. Not run: walking steps, full fetch chain, other classes.

- 2026-12-21 S5c fetch chain STOPPED at the carry (`docs/results/2026-12-21_s5c_fetch_chain.md`): design.md §12.18 phase split (= held-out procedure) + S7 readiness item written. MOCK d1-d4 pass (flag `ugv_fetch_chain`, default OFF). small_box grasp zone (grasp height 3.5 cm) + view pose: GAZEBO 5/5 at 2 cm + 5/5 at 7 cm. **Carry-slip probe (GAZEBO): teleport walking cannot carry a held object** (the object lags each step by ~the step, falls out after ~2 cm, at 0.5-5 cm steps). Chain GAZEBO: d4 REFUSED (never armed) PASS; d1 drone phase FOUND 0.034 m, uav_ugv min 1.932 m, pad 0.048 m, then FAILED_DROPPED in the carry (no false claim). d2/d3 NOT RUN. Waiting for the user's carry decision.

## Host tests
`scripts/test_local.sh`: creates `.venv` from `requirements-dev.txt` on first use, then runs pytest on `tests/`. No ROS or Docker needed.
- 2026-12-21 S5c walking carry (GAZEBO, n=1 each, dev; results note §5.3-5.6): d1 walking run 1 FAILED_DROPPED, d2 FAILED_DROPPED (no false claims). Root causes from saved logs: INC-07 cmd_vel every 0.75 s sim > policy cmd_timeout 0.5 s (start-stop walk, 0.0098 m/s), INC-08 object rotates in the grip excited by it (partial), INC-09 walk did not stop after a drop; fixed (`skyfetch_core/carry_walker.py`: odometry + 20 Hz commands + finger abort). Lower can grasp: impossible top-down (palm meets the can top at the current grasp height). **d1 rerun PASS: FETCHED**, walk 0.068 m/s, can tilt <= 0.11 rad, put down 0.029 m from home, upright; drone FOUND 0.051 m, pad 0.038 m. d2 near-miss: walking footprint 6 mm from the A-B jamb (not fixed). 279 host tests. d3 on hold.
- 2026-12-21 S5c dev chain (GAZEBO, n=1 each; results note §5.7-5.13): flag `ugv_door_crossing` (default OFF; INC-10): door routes approach -> centre -> exit, walk cross-track, stop + align, door centre from the hexapod's OWN lidar (`lidar:=true`); d2 FETCHED (0.016 m from home; door gaps 0.159 / 0.152 m, were 0.006), d3 FETCHED (0.013 m; distractor 0.000 m); d1 FETCHED earlier. One d2 attempt hit a Gazebo freeze (RTF 0.016, cause NOT found) -> `scripts/host_monitor.sh` in every Gazebo run. Drone 0.149 m estimate = PX4 heading lag 2.5-3 deg after fast LOOK turns (confirmed; fix = user's choice, incident with the fix). Setpoint gap metric has 0.2 s log resolution. Servo range: 10 cm 3/5 + 3/5, 15 cm 2/5 + 1/5 (refusals, 0 knocked). S7 readiness: small_box 10/10, mini_cone 10/10 (grasp h 0.065, sinks 1.5 cm), mini_toolbox blocked (needs yaw estimate). 304 host tests.
- 2026-12-21 heading fix + touchdown (results note §5.14-5.17): INC-11 heading fix (flags vision_heading_detections, yaw_rate_cap; default OFF) -> drone estimate 0.019-0.064 m (n=1 x3). **Touchdown 0.356 / 0.397 m/s > 0.3 in d2/d3 (STOP).** From the saved logs: PX4 missed IMU samples (SITL shares the CPU, design.md R15) -> vz estimate error 0.07-0.27 m/s -> thrust cut; gap source NOT confirmed: diagnostic A (no inference) 27 ms/min slip, 3.7 gaps/min = "not decided" by the pre-set rule; B (detector_low_priority) 75.9 / 7.9 -> no fix. Flags detector_low_priority, detector_stop_on_return (default OFF). Node sim-clock stream gaps = frozen-clock artefact (wall max 0.156 s). Toolbox wrist yaw built + host-tested (flag ugv_wrist_yaw), Gazebo check + cone carry walk NOT RUN. 370 host tests.
- 2026-12-21 runs C + protective fix + S7 checks (results §5.18-5.20): C (camera off) slip 38.6 ms/min ~ A (27.0): gaps come with YOLO inference (reading after the results, not confirmed, no incident). **detector_stop_on_return ON: d2 0.248, d3 0.246 m/s touchdown**, return/landing IMU gaps 0.0 / 4.6 per min (0 > 20 ms); search still 9.5-14.7 /min. Toolbox (wrist yaw, user's (2.8, 5.2)): 2 cm 5/5, 7 cm 4/5 (1 refusal), 0 knocked; a partial view passed at confidence 0.5 with 14.75 deg error. Cone carry walk 5/5 held (fingers), slip not measured; wrist held check does not fit the cone (would report a drop). 372 host tests.
- 2026-12-21 user decisions -> design.md §12.20 (held-out procedure: detector_stop_on_return ON; toolbox re-view; held_check_per_class). Toolbox: INC-2026-12-21-12 (gripper finger / hexapod leg counted as handle points: false partial, 2.8-31 deg) fixed -> 7 cm 5/5 (GAZEBO rig, yaw 0.00-0.08 deg; re-view path not exercised). Chain d5 cone: run 1 record lost (script name bug, fixed + test); run 2 FAILED_DROPPED (no false claim): **hexapod plans through unknown map cells** -> walked into the unmapped C-D wall (drone found the cone early; map 20.5 % unknown); not fixed, user's decision. d6 NOT RUN. S7 readiness review `docs/s7_readiness.md`: NOT ready (0/6 held-out scenarios runnable: models / people input; no Gazebo safety harness). 442 host tests.
- 2026-12-22 user: option (b) + hexapod safety layer (design.md §12.21; INC-2026-12-22-01 fixed: flags explore_until_hexapod_path, ugv_unknown_blocked, ugv_lidar_stop_guard, default OFF, forced on in s5c_chain.sh; MOCK reproduces d5, all dev scenarios pass). Models for every brief class + colour, large objects, mannequin (`skyfetch_core/object_models.py`, `sim/gen_objects.py`; not yet spawned in Gazebo). d5 GAZEBO rerun 045259: drone FOUND 0.017 m, hexapod crashed (port attribute shadowed `scan()`, fixed + test). **d5 rerun 050236 STOPPED: SAFETY VIOLATION uav_ugv 1.486 m < 1.5** (explore goal 1.611 m from the stand-in: keep-out 1.65 on 0.1 m cells + 0.117 m overshoot; results §5.23); not fixed, user's decision. d6 NOT RUN. S7 plan (harness, quiet mode, freeze) in the plan file, not built. No program reads heldout/ before S7 (user). 511 host tests.
- 2026-12-22 INC-2026-12-22-02 fixed (user): keep-out planner margin 0.30 m (safety.yaml keepout, pinned) + flag keepout_exact_check (carrot + segment at 1.8 m exactly). GAZEBO (n=1): **d6 toolbox FETCHED (put down 0.013 m from home)**; d5 cone FAILED_DROPPED in the 7.7 m carry (swing in the grip, cause not confirmed); uav_ugv min 1.833 / 1.855 m; touchdown 0.250 / 0.248; return/landing IMU gaps still up to 22.7/min (R15). With all flags OFF the mock d02 is SEARCH_INCOMPLETE (keep-out disc; stated in the test). S7 build started: freeze check (`scripts/s7_freeze.py`), quiet printer (`skyfetch_core/heldout_print.py`), shared case driver (`skyfetch_core/safety_case.py`, mock on it, 13/14 unchanged), people_gt + case_mode node modules (not wired yet). results §5.24.
- 2026-12-22 S7 build (`docs/results/2026-12-22_s7_build.md`): models 28/28 in Gazebo (INC-03 mesh collision fixed); people input (flag people_input; node refuses to start without it); safety harness `scripts/s7_safety.sh` (PX4 restart per case, known map; INC-04/05/06 fixed); quiet held-out mode + freeze check (`scripts/s7_freeze.py`; both entry points refuse without a freeze). **Dev safety suite in Gazebo 13/14, but STOP: s10 took off with a person 1.28 m from the pad (people input lag ~1 s) and the never-monitor missed the 0.21 m hop (trusts PX4 landed)**; user's decision. p1 people chain NOT rerun.
- 2026-12-22 (later) INC-07 fix (fresh people input via gz PosePublisher, takeoff freshness <= 0.2 s + climb re-check, never-monitor by true height) + INC-08/09: dev safety suite in Gazebo s01-s11 PASS (s10 REFUSED for the person); **STOPPED at s12: person_distance 1.20 m during the injection (R12) and the node's safety-stop lands IN PLACE next to the person**; s13/s14, the people chain run, the IMU diagnostic and the cone diagnostic NOT RUN. IMU gaps not in the 06:46-06:50 window (correlate with node CPU bursts, not confirmed). Cone: swing grows with cross-track zig-zag on diagonals (hypothesis). results `docs/results/2026-12-22_s7_build.md` §5-7.
- 2026-12-22 (end) INC-10 person safety stop (retreat >= 1.8 m, land there). GAZEBO: dev safety suite 13/14 (s12 FAIL by score only, never-event within the injection; retreat landed 1.80 m from the person); people chain p1 FETCHED. IMU diagnostic: gaps go with YOLO inference (125 vs 22 /min), NOT control-thread stalls -> no fix. Cone: swing builds at ~2 Hz in every setting (k_ct 0: 0.11-0.23, k_ct 8: 0.32-0.44 rad), smoothing did not help -> no fix, no d5 rerun; cone held check misclassifies tilted held cones (2/7). results s7_build §8. 594 host tests.
- 2026-12-22 (final) user decisions: CPU split (flag sim_cpu_pinning, forced on; proven by affinity) -> IMU gaps 83.8 -> 38.1 / 67.5 /min, still tied to inference: not confirmed as a fix; cone: slower carry / grasp change cannot help (pendulum 1.87-2.08 Hz vs gait 1.6-2.0 Hz) -> documented known limit. Final d1-d6 (GAZEBO, n=1): 4/6 pass (d1, d3, d4, d6), d2 FAILED_DROPPED although the extinguisher was HELD at home (held check view rule fails on a tilted held object: confirmed, not fixed = user's decision), d5 real cone drop; 0 false claims, 0 contacts, 0 safety violations; d1 touchdown 0.293 m/s (watch). S7 NOT ready to freeze. results s7_build §9-10. 597 host tests.
- 2026-12-22 (late) INC-11 fixed: held check fingers-first (replay 89 cases: 0 missed drops, 0 false drops; flag held_check_fingers_first forced on). Slow final descent (flag slow_final_descent: PX4 0.12 m/s below 0.5 m). Final d1-d6: d1 FETCHED touchdown 0.12; d2 SEARCH_INCOMPLETE (explorer 'no reachable goal' in room A, cause NOT found); **d3 touchdown 0.364 > 0.3 = SAFETY VIOLATION, STOP**: EKF2 height estimate lagged truth by 0.18 m in the last 0.4 m (IMU gaps, R15; EV height fused but weak, baro fused too); fix = EKF2 tuning, user's decision. d4-d6 NOT RUN. S7 NOT ready. results s7_build §11.
- 2026-12-22 (night) INC-12 fixed (EKF2 baro off + EVP_NOISE 0.02, landing rate guard): d3 touchdown 0.364 -> 0.175, estimate error 0.183 -> 0.020 m. s7_overnight.sh built + tested on fake suites (not run on held-out). Final d1-d6: d1-d3 FETCHED (touchdown 0.119-0.121), d4 REFUSED, d5 known cone drop, **d6 SAFETY VIOLATION: crash (PX4 'Accel #0 fail: TIMEOUT', attitude failure, rotors hit walls, 1.08 m/s)**; accel timeouts 0/35 flights without the CPU split vs 5/16 with it -> the split is the likely cause; not fixed (user's decision). S7 NOT ready. results s7_build §12.
- 2026-12-22 (final) INC-13: CPU split OFF. Final d1-d6 (GAZEBO, n=1): 0 safety violations, 0 false claims, 0 accel timeouts, touchdowns 0.117-0.120; d1, d2 FETCHED, d4 REFUSED; d3 real drop in the A-B doorway (cause open), d5 no odometry -> walk refused (cause open), d6 hexapod program hung at start (cause open). Known limit: swinging carry of tall objects. S7 NOT ready to freeze. results s7_build §13.
- 2026-12-22 (end) reliability pass (watchdog / timeouts / guaranteed result, odometry pre-check + bridge restart, node ends after a safety stop) + final d1-d6: 0 safety violations / false claims / hangs / accel timeouts, touchdowns 0.120-0.141; d1, d2, d6 FETCHED, d4 REFUSED, d5 cone swing drop (known limit), **d3 small-box drop at the same spot past the A-B wall in 2 of 3 runs, cause NOT found -> user's GO condition NOT met: no freeze, no exam.** results s7_build §14-15.
- 2026-12-22 (night) d3 diagnostic: INC-14 edge grip (small box 42 deg to the pads, fingers 0.0353 = half diagonal) found 3/3; fix flags wrist_yaw_square + grip_width_regrasp (forced on); d3 rerun FETCHED (yaw error 2.0 deg, fingers 0.0250). Then GO (user) -> S7 exam. results s7_build §16.
- 2026-12-23 **S7 exam RUN** (freeze 4464348; `docs/results/2026-12-23_s7_exam.md`): GAZEBO n=3: mission 44.4 % (33.3-50.0), safety 80.0 % (8/10 each, 2 NOT_RUN = SITL battery reset; 8/8 that ran); MOCK 83.3 % / 97.1 %. 0 never-events / contacts / safety stops, touchdowns 0.101-0.120. Found: m03 3 false FOUND (can detected as yellow small_box; scorer missed them) + hand-off crash; m01 can tipped at put-down (swing); m05 rooms C/D unreachable (keep-out discs, likely) and one run ended armed in the air at the wall timeout (PX4 failsafe landed it). mission_v1 / safety_v1 are regression suites now. Fixes = user's decision.
- 2026-12-23 S7 defects fixed (INC-2026-12-23-01..04, 06..11; flags confirm_class_vote, handoff_own_position, abort_lands, explore_stall_blacklist, search_blocked_reason, forced on), DEV GAZEBO n=1: d1-d3 FETCHED, d4 REFUSED, d5 swing drop, d6 SEARCH_INCOMPLETE (explorer 'no reachable goal', cause NOT found); abort landing, explore limit + reasons, quiet logs verified; **put_down_settle NOT working** (wrist signal blind; not forced, user's decision). README + mermaid diagram + log-replay GIF. results `docs/results/2026-12-23_s7_fixes_dev.md`.
- 2027-01-01 README demo film (GAZEBO on Vast, DEV d1, n=1, not an exam; `docs/results/2027-01-01_demo_film.md`): real Gazebo render, follow camera 1280x720 (named exception, design.md §12.25), drone-camera inset with the detector's boxes; film run FETCHED (estimate 0.032 m, pad 0.055 m, can 0.054 m from home), RTF drone 0.962 / hexapod 0.828 on machine 136748; GIF 1.38 MB + 4 stills in README, MP4 not in git. Flags demo_film, demo_detector_frames, box_native_exec (default OFF). INC-2027-01-01-01..05 (box setup / GZ_IP / parameter type / report key). Cost of all film boxes $0.498 (6 boxes incl. a 1-min one; last budget $0.419 of $1.20).
