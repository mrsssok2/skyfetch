# SkyFetch

An air-ground robot team, **in simulation only** (Gazebo Harmonic + PX4 SITL v1.17.0 + ROS 2 Jazzy):

<img src="docs/media/demo_film.gif" alt="Demo film: the drone takes off, explores and finds the yellow can; the hexapod grasps it and carries it home" width="640">

*Gazebo + PX4 SITL, dev scenario d1, not an exam.* The real Gazebo render of one chosen dev run (FETCHED, n = 1), from a
render-only follow camera; inset: the drone camera with the detector's own boxes. Two Gazebo runs (drone phase, then
hexapod phase: the phase split); the trip to the object is teleport steps, only the carry home walks. The GIF plays at
4x sim speed (2x in the film, written on screen, plus 2x). The MP4 is not in git. Every try and its cost:
[docs/results/2027-01-01_demo_film.md](docs/results/2027-01-01_demo_film.md).

![Top-down log replay of a dev run](docs/media/demo.gif)

*Second picture: a top-down replay drawn from the logs of one dev run (`scripts/demo_gif.py`), not a screen capture.*

1. A PX4 **x500 drone** takes off, explores an indoor 4-room lab, builds a map and looks for the asked object with
   its camera (YOLO, onnxruntime, our own decoder).

   <img src="docs/media/film_takeoff.jpg" alt="The drone lifting off its pad" width="400"> <img src="docs/media/film_yolo.jpg" alt="Drone camera frame with detector boxes" width="300">

   *Gazebo + PX4 SITL, dev scenario d1, not an exam. Left: lift-off (true height 0.5 m). Right: the drone camera with
   the detector's own boxes: the yellow can (0.89) and two false "traffic_cone" boxes on the wall.*
2. It hands the object's position and its map to the **Gurdy hexapod** (gurdy2 walking policy + gurdy3 arm).
3. The drone lands on its pad; the hexapod goes out (teleport steps), grasps the object with a wrist-camera visual
   servo, walks it home and puts it down.

   <img src="docs/media/film_grasp.jpg" alt="The hexapod grasping the can" width="350"> <img src="docs/media/film_carry.jpg" alt="The hexapod carrying the can home" width="350">

   *Gazebo + PX4 SITL, dev scenario d1, not an exam. Left: the grasp. Right: carrying the can home (real walking,
   gurdy2's RL policy); the green disc is home.*

## Architecture

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Harmonic (skyfetch_lab, 4 rooms)"]
    X500["x500 + lidar + RGB-D cam"]
    GURDY["Gurdy hexapod + arm + wrist RGB-D + lidar"]
    OBJ["objects / mannequin"]
  end
  subgraph Drone["Drone phase (4 ms physics)"]
    PX4["PX4 SITL v1.17.0<br/>EKF2 (vision pose)"]
    XRCE["uXRCE-DDS agent"]
    NODE["mission_node (ROS 2)<br/>explorer · door crossing · safety filter<br/>YOLO + colour vote · target tracker"]
    SLAM["slam_toolbox (mapping only)"]
  end
  subgraph Hexapod["Hexapod phase (1 ms physics)"]
    CHAIN["fetch chain<br/>route · servo · grasp · carry · held check · put-down"]
    POLICY["gurdy2 walking policy (ONNX)"]
    ARM["arm controller"]
  end
  SAFE["config/safety.yaml<br/>(thresholds, pinned by tests)"]
  X500 <--> PX4
  PX4 <--> XRCE <--> NODE
  X500 -- scan --> SLAM -- map --> NODE
  X500 -- camera --> NODE
  NODE -- "hand-off: FOUND + position + map + people" --> CHAIN
  CHAIN --> POLICY --> GURDY
  CHAIN --> ARM --> GURDY
  GURDY -- "wrist cam, lidar, odometry" --> CHAIN
  SAFE -.-> NODE
  SAFE -.-> CHAIN
```

- `skyfetch_core/`: all mission logic as plain Python (no ROS), unit-tested on the host.
- `skyfetch_mock/`: a fast kinematic mock of both robots for the same logic (a full mission in about 1 s).
- `ros2_ws/src/skyfetch_uav/`: the ROS 2 node around `skyfetch_core` (PX4 offboard, sensors, logging).
- `scripts/`: Gazebo runs (`s5c_chain.sh` = one full mission, `s7_safety.sh` = safety cases, `s7_overnight.sh` = exam).
- `config/flags.yaml`: every feature behind a default-off flag; the runs force the ones they need.
- Design, stage list and test plan: [docs/design.md](docs/design.md). Every root cause: [docs/incidents/incidents.jsonl](docs/incidents/incidents.jsonl).

## Results (honest)

### S7 held-out exam (2026-12-23, Gazebo, n = 3 runs)
Suites written by an independent author and never opened by the developer (Claude) before the exam; after the run
they are regression suites. Details: [docs/results/2026-12-23_s7_exam.md](docs/results/2026-12-23_s7_exam.md).

| suite | run 1 | run 2 | run 3 | mean | range |
|---|---|---|---|---|---|
| mission_v1 (6 scenarios) | 3/6 | 2/6 | 3/6 | **44.4 %** | 33.3-50.0 % |
| safety_v1 (10 cases in Gazebo) | 8/10 | 8/10 | 8/10 | **80.0 %** | **8 of 8 cases that ran passed**; 2 NOT_RUN (SITL resets the battery while disarmed) |
| MOCK, same suites | | | | mission 83.3 %, safety 97.1 % | |

- Safety: 0 never-events, 0 wall contacts, 0 safety stops, touchdowns 0.101-0.120 m/s; 1 PX4 accelerometer timeout
  (at start-up, before arming) in 48 logs.
- **3 false claims**: in m03 (expect NOT_FOUND) the drone reported FOUND in all 3 runs (a yellow can taken for a
  yellow small box); the scorer missed them because the hexapod then crashed. Counted here.
- One run ended with the drone armed in the air at the node's time limit; PX4's own failsafe landed it (0.120 m/s).

### Root causes found in the exam, and what was done (after the exam, dev scenarios only)
| exam failure | root cause | fix (flag) | dev check |
|---|---|---|---|
| m03 false FOUND x3 | tracker confirmed the asked label on 3 hits, ignoring 9 hits of another label at the same spot | asked label must beat every other label there by 1.5x (`confirm_class_vote`) | d02_absent rerun: NOT_FOUND, complete |
| m03 hexapod crash x3 | hand-off position came from the scoring code (absent without a target) | own track position; FOUND without a valid position is not claimed (`handoff_own_position`) | host tests (not hit in Gazebo) |
| m03 labelled FAILED_TIMEOUT | fallback called every missing result a timeout | rc 124 = timeout, else FAILED_CRASH | host tests |
| m05 run 2: ended in the air | wall time limit ended the node without a land command | the node lands itself, person / hexapod rules apply (`abort_lands`) | d1 with a 30 s limit: landed by the node, 0.119 m/s |
| m05 run 2: 48 min loop | explore time limit never fired (`explore_t0 = 0.0` read as unset) + a goal giving no new cells re-picked forever | `is None` check; stalled goals blacklisted (`explore_stall_blacklist`) | d5 with a 60 s explore limit: timeout fired, reasons printed |
| m05 x3: no reason for SEARCH_INCOMPLETE | the report never checked why doors were unusable | per-room reasons, 1.8 m margin unchanged (`search_blocked_reason`) | d5 with a 60 s explore limit: timeout fired, reasons printed |
| m01 run 2: can tipped over | put down while still swinging (0.57 rad) | **accepted as part of the swing limit** (user): the wrist-camera swing signal was shown not to work in Gazebo | - |
| process: target seen in a log | held-out quiet mode did not cover case logs | quiet logs + `scripts/s7_status.sh` | host tests |

### After the exam: DEV verification (Gazebo, n = 1 each; [docs/results/2026-12-23_s7_fixes_dev.md](docs/results/2026-12-23_s7_fixes_dev.md))
| d1 can | d2 extinguisher | d3 small box | d4 ask chair | d5 cone | d6 toolbox |
|---|---|---|---|---|---|
| FETCHED | FETCHED | FETCHED | REFUSED | FAILED_DROPPED (swing limit) | SEARCH_INCOMPLETE (open bug R16) |

0 never-events, 0 safety stops, 0 accelerometer timeouts, touchdowns 0.118-0.122 m/s in all 11 dev runs.
Not re-run: the held-out suites (they are regression suites now; no re-scoring).

### Known limits
- **Swinging carry of tall objects** (cone, extinguisher): they can swing out of the grip at the gait frequency
  (pendulum 1.87-2.08 Hz vs gait 1.6-2.0 Hz); drops are reported, never claimed as FETCHED.
- **Put-down tip-over (part of the same swing limit):** an object still swinging when the carry ends can tip over at
  the put-down (S7 m01 run 2: a can at 0.57 rad, delivered but lying on its side, scored FAIL). The robot has no
  working swing sensor yet; the wrist-camera attempt (`put_down_settle`, off) was blind in Gazebo.
- **Open bug - explorer gives up beside an open door** (design.md R16): 3 dev runs ended SEARCH_INCOMPLETE with
  "no reachable goal" next to an open door, no safety margin blocking it. Cause not found; reported honestly, never
  as NOT_FOUND.
- The drone's pose comes from the simulator (a real drone needs visual-inertial odometry); SLAM runs mapping-only.
- Teleport-free walking only at 1 ms physics (RTF ~0.4); the drone phase runs at 4 ms.
- PX4 misses IMU samples while YOLO runs (shared CPU); the detector stops on the way home, touchdown is slowed.
- Safety cases that need a low ground battery cannot run in SITL.
- Every number above has its n; most dev results are n = 1.

## Running
- Host tests (no ROS / Docker): `scripts/test_local.sh` (~660 tests, ~3 min).
- Mock mission: `.venv/bin/python scripts/run_mock.py tests/dev/mission_dev_v1.yaml`.
- Gazebo (Docker image `skyfetch/px4:jazzy-v1.17.0`, one heavy job at a time via `scripts/gpu_lock.sh`):
  `scripts/s5c_chain.sh d1_can tests/dev/s5c_dev_v1.yaml`.
- The detector weights (`models/detector/det_v32_s.onnx`) and the walking policy are not in the repo (licence).

## Licence
MIT ([LICENSE](LICENSE)). Third-party material and the licences of the (not included) model weights: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
