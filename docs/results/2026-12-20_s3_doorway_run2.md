# S3 doorway check, run 2: aligned, slow door crossing, both directions (2026-12-20)

**Kind of evidence:** GAZEBO + PX4 SITL v1.17.0, headless, 4 ms physics, drone only, one container, under the GPU lock. **n = 1 run** (`results/s3/doorway_20261220T095727`, git-ignored). Dev check, not held-out.

**Outcome: all 4 doors pass in both directions under the unchanged rule (max off-centre ≤ 0.07 m and no contact).**
- Worst crossing: **0.020 m** off-centre.
- Smallest prop–wall gap: **0.113 m**.
- **0 wall contacts.** The contact sensors are proven working in the same run (positive control below).

## Your decisions (2026-12-20) and what was changed
- **0.07 m rule unchanged** everywhere. The door zone, the analysis and the threshold are the same as in run 1.
- **(b) The flight changed, not the world.** `skyfetch_core/doors.py` + `Flight`, behind the **default-off** flag `door_align_crossing`; values in `config/mission.yaml`:
  - **Finding the door:** a door is found in the map as a free gap narrower than 1.4 m along the planned path. The drone uses only its map, not the world file.
  - **Approach:** a point 1.2 m before the door, on its centreline (run 1 used 0.8 m). There the drone waits until it is within 0.04 m of the point, for at most 5 s.
  - **Crossing:** approach → door centre → exit point 1.2 m past the door, at **0.25 m/s** (cruise is 0.5 m/s).
  - **This run:** the doorway script forces the flag on, because it measures this feature. The mission uses it only when the flag is on.
  - **Tests, written first:** `tests/test_doors.py` (8 tests):
    - door detection in both directions;
    - no false door inside a room;
    - path on the centreline, slow segments, every segment clear of walls;
    - exit point shortened when the far side is not mapped;
    - flight segment speed and the capped align wait;
    - the flag;
    - the route crosses every door both ways.
- **Contact sensors fixed first** (INC-2026-12-20-05, same cause as gurdy4 INC-2026-11-29-10): the topic must sit in `<contact><topic>`, not at sensor level.
  - Proven before the flight with `scripts/s3_contact_probe.sh` (gz only, `results/s3/contact_probe_20261220T*`):
    - box dropped on open floor: **0** wall-contact lines;
    - box overlapping the west wall: **1497** lines, all `wall_2` (the west wall).
  - Proven again in this run after landing: a box overlapping the west wall gave 0 → **957** lines.

## Results per crossing
Route: rooms A→B→C→D→A, then A→D→C→B→A. Altitude 1.0 m; 15 s hold at each door centre. Door zone: ±0.6 m across the wall, and the door span ±0.2 m.

| Door | Direction | Max off-centre (zone) | Off-centre during the 15 s hold | Smallest prop–wall gap (2D, r 0.38 m) | Wall contacts | Too tight? |
|---|---|---|---|---|---|---|
| A-B | A→B | 0.012 m | 0.010 m | 0.113 m | 0 | no |
| A-B | B→A | 0.015 m | 0.007 m | 0.115 m | 0 | no |
| B-C | B→C | 0.016 m | 0.008 m | 0.115 m | 0 | no |
| B-C | C→B | 0.013 m | 0.005 m | 0.114 m | 0 | no |
| C-D | C→D | 0.014 m | 0.004 m | 0.116 m | 0 | no |
| C-D | D→C | 0.020 m | 0.010 m | 0.114 m | 0 | no |
| D-A | D→A | 0.013 m | 0.004 m | 0.116 m | 0 | no |
| D-A | A→D | 0.015 m | 0.005 m | 0.115 m | 0 | no |

- Each crossing has about 405 zone samples and 300 hold samples.
- **Hold altitude:** 0.998–1.002 m.
- **Align wait:** no 5 s timeout. From the start of each leg to the door centre took 8.1–10.7 s sim (approach, align wait and slow crossing).
- **Comparison with run 1** (0.8 m approach, cruise speed through the door, one direction): 0.041 / 0.073 / 0.070 / 0.069 m before, 0.012–0.020 m now. Each figure is n = 1.
- **Contacts:** 0 wall-collision lines on the raw gz topic during the flight. 0 messages also on the bridged ROS topic, which ties contacts to a crossing.
- **EV axis check:** PX4 vs ground truth 0.002 m on both axes, signs correct.
- **Landing:** landed and disarmed, 0.213 m from the pad centre (script's landing, not the mission's).
- **Time:** 301.8 s sim / 302.8 s wall, takeoff → disarm: **RTF 0.997**.
- **RAM:**
  - WSL used peak 2253 MB, available min 5689 MB.
  - Container peak 541 MiB.
  - RSS peaks: gz server 516 MB, doorway node 90 MB, ev_bridge 85 MB.
  - Whole-GPU memory peak 911 MiB.
- **Contact probe (gz only):** WSL peak 1829 MB, container 173 MiB.

## Limits
- **n = 1.**
- **The door centre came from a ground-truth map** at the SLAM resolution, 0.05 m. Its lateral error there is 0.000 m; along the crossing direction it is 0.0125 m.
  - **NOT tested:** finding the door on a real slam_toolbox map, where wall edges are noisier.
- **The "contacts outside the doors" count depends on the ROS bridge.** It received 0 messages in this run, but no positive control was sent over the bridge. The authoritative count is the raw gz recorder, which has a positive control.
- **The flag `door_align_crossing` is default OFF.** The exploration mission flies doors this way only if the flag is on: your decision.

## NOT RUN
- Lidar + slam_toolbox mapping, exploration, the mission's return and landing (S3 steps 3–4).
- `mission_node` in Gazebo.
- Repeat runs.
