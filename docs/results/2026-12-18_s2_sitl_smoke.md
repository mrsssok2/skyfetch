# S2: Docker image + first PX4 SITL flight + RAM / RTF (2026-12-18)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless. Dev smoke runs only: **n = 1 clean run per config** (2 for the camera config). This is not a held-out result.
Each run held the shared GPU lock for its whole length; the lock was free before every run.
Raw outputs are in `results/s2/` (git-ignored, local only).

## 1. Image `skyfetch/px4:jazzy-v1.17.0`
- Built `FROM gurdy2/ros:jazzy`. The base image id is unchanged after the build: `sha256:1a21daf9…e958d6`. No base image was rebuilt or deleted, and nothing was pruned.
- Contents:
  - PX4 v1.17.0 built from source (`px4_sitl_default`, 1139 targets) against the base image's vendor Gazebo (gz-sim 8.15.0, gz-transport13 13.6.0, gz-msgs10 10.4.0).
  - Micro-XRCE-DDS-Agent v2.4.3.
  - px4_msgs `release/1.17`.
  - ros-jazzy-ros-gz-bridge.
- Build 1 failed after 1505 s (INC-2026-12-18-02: pip vs Debian numpy).
- Build 2 succeeded in **1754 s**. WSL used peaked at **4334 MB**, with **3608 MB** minimum available.
- Size: **14.15 GB**, of which 5.87 GB is the base, so the derived layers add 8.29 GB. One 2.47 GB layer is probably the `chown -R ubuntu` re-copying /opt/px4. This could be trimmed in a later rebuild; not done now.

## 2. First flight: takeoff to 1.0 m → hover 10 s → PX4 land → auto-disarm
`scripts/s2_smoke.sh CONFIG` runs everything in one container (`--memory 6g --network none`):
- gz server (headless) with PX4's `default.sdf` world;
- PX4 SITL in standalone mode;
- the uXRCE agent;
- the /clock bridge;
- `scripts/s2_first_flight.py`, which runs the S1 `Flight` and `SafetyFilter` through the new `Px4Ros` adapter at 20 Hz on sim time.

Our PX4 params (`config/px4_params.yaml`) were applied and read back OK, except the indoor estimator params EKF2_* and COM_ARM_WO_GPS. **GPS stays on in S2**; external vision comes in S3.

Pass criteria, fixed before the runs: offboard + arm accepted, hover within ±0.10 m of 1.0 m, xy drift ≤ 0.20 m, landed + disarmed, touchdown ≤ 0.3 m/s.

| Config | Result | Hover z min–max (m) | xy drift max (m) | Touchdown (m/s) | Flight wall (s) |
|---|---|---|---|---|---|
| drone | PASS | 0.924–1.037 | 0.037 | 0.209 | 38.2 |
| drone + hexapod (standing, arm) | PASS | 0.924–1.010 | 0.033 | 0.240 | 45.0 |
| drone + hexapod + camera, run a | PASS | 0.924–1.006 | 0.028 | 0.259 | 40.0 |
| drone + hexapod + camera, run b | PASS | 0.923–1.010 | 0.031 | 0.256 | 40.0 |

- **Touchdown speed** is the peak descent speed over the last 0.10 m above the start height, before PX4 reports "landed" (82–195 odometry samples per run).
  - The vertical speed at the moment of the "landed" flag is about 0 (0.001 m/s), because the land detector fires after the drone has stopped. That value is not used as touchdown speed.
- PX4 log sequence in every passing run: "Armed by external command", "Takeoff detected", "Landing at current position", "Landing detected", "Disarmed by landing".
  - Command acks: DO_SET_MODE (176), ARM (400) and NAV_LAND (21) were all accepted (result 0).
- **Frames check (weak):** at the end of the drone run, Gazebo pose (0.983, 0.961) agreed with PX4 local end position + spawn point (0.952, 0.963) within 0.03 m.
  - It is weak because the drone barely moved in x/y. A real axis-sign check needs a lateral move (S3).
  - With GPS on, the PX4 local origin is the spawn point, not `map`. S3 sets the map frame through external vision.
- PX4 warning: `LNDMC_Z_VEL_MAX > MPC_LAND_SPEED, updating 0.250 -> 0.208`.
  - PX4 lowers the land-detector speed limit itself because our MPC_LAND_SPEED is 0.25. Landing and disarm still worked. To revisit in S3.

## 3. RAM and real-time factor (clean runs, after INC-2026-12-18-08)
**RTF** = sim-clock seconds / wall seconds, sampled every 2 s on /clock during the flight (n = 19–22 samples per run).

| Config | RTF mean (min–max) | Container peak | gz server RSS peak | WSL used peak / avail min | Startup to "PX4 ready" (†) |
|---|---|---|---|---|---|
| drone | 1.000 (0.997–1.002) | 299 MiB | 203 MB | 1490 / 6451 MB | 19 s |
| drone + hexapod | 1.001 (0.997–1.019) | 867 MiB | 826 MB | 2027 / 5915 MB | 57 s * |
| drone + hexapod + camera, run a | 1.001 (0.998–1.019) | 620 MiB | 609 MB | 1853 / 6089 MB | 61 s * |
| drone + hexapod + camera, run b | 0.981 (0.870–1.002) | 607 MiB | 611 MB | 1858 / 6083 MB | not recorded |

\* Includes the hexapod spawn and controller start. The colcon build of our workspace inside the container runs before this and is not counted.

† Startup times are from the earlier runs of each config (18:44 / 18:55 / 19:00), when the stray grep of INC-08 was using RAM and CPU. The clean re-runs did not print them. n = 1 each.

Other processes (RSS peak, all configs):
- python3 flight node ~82 MB
- `ros2 launch` ~82 MB
- ros_gz_bridge ~50 MB
- MicroXRCEAgent 27 MB
- px4 20 MB
- robot_state_publisher 34 MB

Not explained: the gz server RSS was higher with the hexapod alone (826 MB) than with hexapod + camera (609–611 MB). n = 1–2; I report it as measured.

**Camera (our 320x240 RGB-D, 5 Hz configured):**
- 199 / 193 RGB frames and 199 / 193 depth frames in 40 s wall (runs a / b), i.e. 4.8–5.0 Hz.
- Rendering goes through **Mesa d3d12 on the WSL GPU**: the gz server had `libd3d12.so`, `libd3d12core.so`, `libdxcore.so` and `libEGL_mesa.so` mapped.
- nvidia-smi showed 333–638 MiB used and 5–54 % utilisation. Those are **whole-GPU** numbers (Windows included), not our share.

**Hexapod:** spawned with its arm at home (1, 3).
- All 4 controllers active: joint_state_broadcaster, joint_pd_controller, arm_controller, gripper_controller.
- Base pose (1.000, 3.000, z 0.104); stance body height is 0.11.

## 4. Incidents found and fixed in S2 (`docs/incidents/incidents.jsonl`)
- **INC-2026-12-18-02:** pip could not upgrade the base image's Debian numpy. Fix: a pip constraint keeps the base numpy (1.26.4).
- **INC-2026-12-18-03:** the smoke script's `dx` helper sourced the entrypoint, whose `exec "$@"` replaced the shell, so every check passed without running.
- **INC-2026-12-18-04:** PX4 started without `-d` opened its interactive shell, which looped on EOF and wrote a 4.0 GB log. That run was stopped by its exact PID and its own container.
- **INC-2026-12-18-05:** in standalone mode the gz server must start with PX4's `gz_env.sh` (server.config loads the IMU / baro / mag / NavSat systems). Without it, PX4 saw no sensors.
- **INC-2026-12-18-06 (code bug, skyfetch_core):** `Flight.hold()` froze the *measured* z, so after takeoff (done within 0.08 m) it hovered at about 0.92 m.
  - Fixed: it now holds the commanded altitude.
  - New test `tests/test_flight_hold.py` fails before the fix and passes after.
  - Host tests: 83 pass. MOCK dev sets re-run after the fix are unchanged: mission 3/3, safety 13/14 (s12, the known v1-scoring failure, R12).
- **INC-2026-12-18-07:** the hexapod's custom controllers did not load because the controller manager runs inside the gz server, which started before our workspace was built. Fix: build before gz starts.
- **INC-2026-12-18-08:** an orphaned `grep` from the stopped run (INC-04) held 2.2 GB of RAM for 39 min.
  - Stopped by its exact PID.
  - WSL-wide RAM numbers from 18:23–19:00 were inflated, so all three configs were re-measured. Only the clean numbers are reported above.

## 5. NOT RUN / not shown in S2
- **Hexapod walking was NOT RUN.** The hexapod only stood. RTF with the RL walking policy + gait + Nav2 is not measured, so the RTF numbers above say nothing yet about real walking.
- Indoor flight with external vision (EKF2_EV_CTRL, GPS off), the `skyfetch_lab` world, lidar, Nav2, the detector, and the doorway position-hold check: S3 and later.
- The drone camera was rendered and counted, but **no detector ran** on it.
- A lateral flight / axis-sign check: S3.
- The arm "fold" goal at spawn ended **ABORTED** (`goal_time_tolerance` exceeded by ~1.0 s) in both hexapod configs.
  - In gurdy3's committed logs the same goal ends SUCCEEDED.
  - **Root cause not found** (hypothesis only, so not in the incident log). Needs checking before S5 (grasp).
- `compose.yaml` was not written; `scripts/s2_smoke.sh` holds the container flags.
- Gazebo logged `libGstCameraSystem.so` not found (a PX4 server.config video-streaming plugin we don't use). No effect seen.

## 6. Arithmetic only (not a measurement)
The MOCK mission d01 took 303.4 s sim time. At the measured RTF of about 1.0, its flight part would take about 5 min wall.
This does not hold for walking: walking RTF is unmeasured.
