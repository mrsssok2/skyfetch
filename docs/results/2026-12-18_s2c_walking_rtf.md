# S2c: walking RTF (hexapod walks while the drone hovers), 2026-12-18

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, one container, under the GPU lock. **n = 1 valid run.** This is a dev measurement, not a held-out result.
Raw outputs are in `results/s2/smoke_walk_*` (git-ignored).

**Rule fixed before the result** (design.md §12.6, commit 4caa71e): if walking RTF mean ≥ 0.5, the held-out mission runs use real walking; otherwise teleport walking.

## Setup (`scripts/s2_smoke.sh walk`)
- The S2 camera config: x500 with a 320x240 RGB-D camera at 5 Hz, rendered on the GPU (d3d12).
- Hexapod with arm, IMU on, gurdy2's selected policy `terrain_dr2_15M` via gurdy3's `policy_node` (50 Hz).
- Sequence:
  1. The drone takes off to 1.0 m at (1, 1) and hovers for 60 s sim.
  2. Once it hovers, the hexapod stands for 10 s sim.
  3. It walks with /cmd_vel 0.10 m/s forward for 30 s sim, then stops for 5 s.
  4. The drone lands.
- Distance, speed, tilt and falls come from the hexapod's ground-truth odometry. A fall means body z < 0.06 m or roll / pitch > 45°.

## Runs, all reported
| Run | Physics step | Outcome |
|---|---|---|
| 192043 | 0.004 s | Hung: Gazebo stalled when the hexapod spawned with sensors (INC-2026-12-18-09, duplicate Sensors system). Fixed. |
| 193312 | 0.004 s | Stopped before the flight: `gurdy_policy` was not built (INC-2026-12-18-10). Fixed. |
| 193455 | 0.004 s (PX4 default world) | Complete, but **the hexapod did not walk**: 0.027 m in 30 s (−99 %). No fall, max tilt 5.2°. Its RTF (walk 0.962, n=15) is **not a walking RTF** and is not used. Root cause INC-2026-12-18-11: the policy needs 1 ms physics. |
| **193819** | **0.001 s** (`sim/worlds/default_1ms.sdf`) | **Valid measurement**, numbers below. |

## Result (run 193819)
**RTF** (sim s / wall s, 2 s samples on /clock):

| Window | RTF mean | Min | Max | Samples |
|---|---|---|---|---|
| Walking (30 s sim) | **0.418** | 0.227 | 0.553 | 35 |
| Standing before the walk | 0.420 | 0.328 | 0.521 | 11 |
| Whole drone flight | 0.415 | 0.226 | 0.555 | 109 |

Standing and walking RTF are the same: the 1 ms physics step sets the cost, not the walking.

**Walk:**
- 2.813 m forward and 0.257 m sideways in 30 s sim.
- Speed 0.094 m/s, error −5.8 % against 0.10 m/s.
- **0 falls**; max tilt 3.4°, min body z 0.080 m.
- The hexapod went from (1.00, 3.00) toward +x, so it stayed more than 1.5 m from the drone.

**Drone while the hexapod walked:** S2 criteria PASS.
- Hover 0.924–1.020 m, xy drift 0.045 m.
- Touchdown 0.265 m/s (125 samples).
- Landed and disarmed.

**RAM:**
- WSL used peak 1988 MB, available min 5954 MB.
- Container peak 750.5 MiB.
- RSS peaks: gz server 633 MB, policy_node 94 MB, flight node 86 MB, `ros2 launch` 84 MB, bridges 56 MB.

**Camera:** 82 RGB and 83 depth frames in 40 s wall (2.1 Hz wall). At RTF 0.42 that is about 5 Hz sim time, as configured. Rendering went through d3d12 (`libd3d12.so` mapped).

**Policy timing:** policy_node tick (obs + ONNX + mapping) mean 0.48–0.51 ms, max 4.8–7.8 ms over 500 ticks.

## Decision (by the pre-fixed rule)
**0.418 < 0.5 → the held-out mission runs use TELEPORT walking** (design.md §12.6).

## Consequences for S3 and later
- Every world with the walking hexapod must step at **0.001 s**, including `skyfetch_lab` in S3.
- At that step, every run with the hexapod present runs at about **0.4x real time**, even when only the drone flies. The 2400 s mission budget is sim time, so a full mission takes about 6000 s of wall time. That is arithmetic, not a measurement.
- Option for S3 to consider, not decided: drone-only phases (S3 / S4) could use the 4 ms step when no hexapod is spawned.

## NOT RUN / limits
- n = 1 valid run. No repeat, and no run without the drone camera.
- No Nav2, mapping, turning or arm motion, and no `skyfetch_lab` world.
- The open item R13 (arm fold ABORTED at spawn) was **not investigated**, as you decided. In this run the arm's state during walking was not measured.
- `onnxruntime` 1.20.1 was already in the base image; the new Dockerfile layer installed nothing (image +13 KB).
