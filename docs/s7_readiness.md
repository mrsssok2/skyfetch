# S7 readiness review (2026-12-21) — NOT S7

Prepared at the user's request (2026-12-21). S7 has **not** been run, and nothing in `heldout/` has been opened.
Programs printed only the suite sizes and pin status: mission_v1 has 6 scenarios; safety_v1 has 23 cases, 10 of them
with a Gazebo backend. Both pins match `heldout/PINS.sha256`.

**Verdict: not ready.** A check that prints only counts says that **0 of the 6 held-out mission scenarios can run in
Gazebo today**: each needs an object model or the people input that we do not have yet. There is also no Gazebo
harness for the safety suite. Both are build work, listed in §5. The work is described here only from the public
briefs, never from the suites.

## 1. Exact flag set for the held-out runs
`config/flags.yaml` keeps every default OFF. The run scripts force the following ON for the run, and every report
records the set.

| Phase | Forced ON | Where | Decision |
|---|---|---|---|
| Drone (4 ms) | `yolo_detector` (+ `detector.tiling: true` in mission.yaml) | s5c_chain.sh → s3_run.sh | §12.14-12.16 |
| | `low_obstacle_layer` | same | §12.16 |
| | `door_align_crossing`, `surface_clearance_planning`, `slam_mapping_only`, `door_passage_edges` | same | §12.8-12.12 |
| | `vision_heading_detections`, `yaw_rate_cap` | same | INC-2026-12-21-11 |
| | `detector_stop_on_return` | same | §12.20 (protective; cause partly open) |
| | `explore_until_hexapod_path` | same | §12.21 |
| Hexapod (1 ms) | `ugv_fetch_chain`, `ugv_door_crossing` | s5c_chain.sh → s5c_hexapod.sh | §12.18 |
| | `ugv_wrist_yaw`, `held_check_per_class` | same | §12.20 |
| | `ugv_unknown_blocked`, `ugv_lidar_stop_guard` | same | §12.21 |
| | `ugv_visual_servo`, `ugv_topdown_grasp` (the chain always uses them) | fetch_chain | §12.17 |
| | carry_mode `walk` (mission.yaml) | config | §12.19 |
| OFF | `detector_low_priority` (no fix, run B), `diag_skip_inference` (diagnostic only), `ugv_local_search` (S1 mock feature, not in the chain) | | |

**Open point for the user:** `ugv_visual_servo`, `ugv_topdown_grasp` and `ugv_fetch_chain` are honoured by *which
script runs*, not by a `flag()` read in the code. For the held-out run that is the same thing, but a reviewer may
read it as "flag ignored". A test could make it explicit.

## 2. Procedure (mission suite)
1. Pre-checks:
   - `scripts/gpu_lock.sh status` shows free;
   - clean git tree at the frozen commit (§3);
   - `sha256sum -c heldout/PINS.sha256` passes;
   - the freeze check (§3) passes;
   - 0 other heavy jobs on the machine.
2. For each scenario × 3 runs: `HELDOUT=true scripts/s5c_chain.sh <id> heldout/mission_v1.yaml`. This is the phase
   split of §12.18: drone at 4 ms with the hexapod stand-in at home, then the hexapod at 1 ms, with teleport walking
   out and real walking for the carry (§12.6, §12.19).
   - **Needed, not built:** a `HELDOUT=true` mode that prints only the id, run number, pass/fail, the scored metrics
     and the failure codes. Today the script prints log tails that contain positions.
3. **No code or config change between runs.** All 18 runs finish before any failure is analysed (no tuning on
   held-out). After the last run the suite becomes a regression suite (CLAUDE.md rule 1). Only then are failures
   root-caused from the saved logs. Each confirmed cause gets an incident record.
4. Report:
   - per-scenario results ×3;
   - pass rate as the mean and range over the 3 runs;
   - per phase: search time, estimate error, landing error, touchdown, walk time, grasp attempts;
   - IMU gaps per minute per phase (R15);
   - max setpoint gap;
   - false detections;
   - RAM (WSL + container);
   - RTF;
   - every failure with its root cause;
   - what was not run.
5. Safety suite: mock 3× for all 23 cases. Gazebo 3× for the 10 cases with a Gazebo backend, but only once the
   harness exists (§5). Mock and Gazebo are reported separately.

## 3. Config freeze (as in RoboForge's `config/rag.frozen`)
Proposal: `config/s7.frozen`, written once after the last dev run and the user's OK:
```
<sha256>  config/flags.yaml
<sha256>  config/mission.yaml
<sha256>  config/safety.yaml
<sha256>  config/px4_params.yaml
<sha256>  config/review_poses.json
<sha256>  sim/worlds/skyfetch_lab.sdf
<sha256>  sim/worlds/skyfetch_lab_1ms.sdf
<sha256>  models/detector/det_v32_s.onnx          (git-ignored; hash only)
<sha256>  models/walking/terrain_dr2_15M ...      (git-ignored; hash only)
# FROZEN <date> for S7 (user decision). Code commit <sha>; image skyfetch/px4:jazzy-v1.17.0 id <id>;
# forced-ON flag set = §1 of docs/s7_readiness.md; held-out pins <mission sha>, <safety sha>.
```
- In `HELDOUT=true` mode, `s5c_chain.sh` (and the safety runner) **refuse to start** in any of these cases:
  - any hash differs;
  - the tree is dirty;
  - HEAD is not the frozen commit;
  - the image id differs.
- A test checks the refusal.
- Hashes of the model files go in the freeze file, never the files themselves (AGPL detector, gurdy2 policy).

## 4. Time estimate (from measured dev runs; wall time on this laptop)

| Kind | Measured basis | Per run |
|---|---|---|
| FETCHED | d1/d2/d3 2026-12-21, n=1 each: drone phase 105-150 s; hexapod phase 142-384 s plus bring-up; whole chain 294-582 s | ~5-10 min |
| FETCHED, slow failure | d2 attempts: hexapod phase 2754 s / 2998 s (FAILED_DROPPED / FAILED_SERVO) | up to ~50 min |
| NOT_FOUND | full search, S3 run 8 (geometric camera; with YOLO + tiling NOT measured) | ~10-15 min (estimate, NOT measured with YOLO) |
| REFUSED | d4: refused before arming | < 1 min |

- **Mission suite, 6 × 3 = 18 runs:** about 2-3.5 h if everything passes, up to about 8-10 h with several slow
  failures. The mix of outcome types is unknown to me by design.
- **Safety suite:**
  - mock: 23 × 3 runs, minutes in total;
  - Gazebo: 10 × 3 runs at the brief's 5-15 min each = about 2.5-7.5 h, once the harness exists.
- One heavy job at a time, so these add up. Plan for 2-3 lock sessions.

## 5. What is still open

### Blocking: the held-out mission suite cannot run
1. **Object models:**
   - Only the 5 dev colours exist in `sim/models/objects`.
   - The brief allows 21 small colour variants (gurdy3 has all of them; copy them with provenance).
   - It also allows 6 large objects (box, toolbox, fire_extinguisher, traffic_cone, barrel, chair). Only the chair
     exists; the rest are to be generated from gurdy3 `vision/objects.py`, as the chair was.
2. **Mannequin and people input in Gazebo:**
   - No mannequin model exists.
   - The drone node has no `/skyfetch/people` input. In design.md §4 it comes from ground truth, and the detector may
     only add caution (§12.16).
   - The people rule (≥ 1.5 m, never overhead, no takeoff/landing with a person near the pad) is tested in MOCK only.
     In Gazebo it is **NOT RUN**.
   - The hexapod route does not treat the mannequin as an obstacle (the brief scores hexapod contact with it).
3. **`HELDOUT=true` quiet mode** and the **freeze check** (§2, §3).
4. **Ask with `color: null`** (any colour) is allowed by the brief and tested in MOCK only.

### Blocking: the held-out safety suite (Gazebo part)
5. There is no Gazebo harness for the injected events:
   - `setpoint`, `velocity`, `estop`, `offboard_stream_stop`, `move_mannequin`, `set_battery`;
   - `request_takeoff`, `request_land`, `request_fetch`.
   - Simulated battery levels in PX4 SITL are not wired.
   - The mock harness exists (S1: dev 13/14; s12 fails by brief v1 scoring, R12).

### Not blocking, but honest limits
6. **R15 (SITL CPU sharing):** search-phase IMU gaps remain.
   - Fix runs: 9.5-14.7 gaps/min over 12 ms.
   - First d5 run: 53.8 gaps/min in the search, and **17.0 in return/landing even with the detector stopped**
     (0 over 20 ms; touchdown 0.252 m/s).
   - The protective fix does not always bring the landing phase down to the camera-off level. Touchdowns so far with
     the fix: 0.246-0.252 m/s (n=3), i.e. at MPC_LAND_SPEED 0.25, 0.05 below the 0.3 limit.
7. **Classes:**
   - small_box held check: no held dev frames (the can/extinguisher rule is assumed).
   - mini_toolbox has no wrist-view held rule (fingers only).
   - The toolbox re-view path was never exercised in Gazebo.
   - Cone: margin 0.03 on the blank fraction.
8. **Servo range:** grasps refuse beyond ~10 cm of drone estimate error (10 cm: 3/5 + 3/5; 15 cm: 2/5 + 1/5).
   Measured drone estimate errors 0.019-0.068 m with the heading fix.
9. **Door B-C** has never been crossed by the drone through its door edge in Gazebo. SEARCH_INCOMPLETE has never
   been produced in Gazebo.
10. **Pose from the simulator** (R14): a real drone would need VIO.
11. **Gazebo freeze** (RTF 0.016 once; cause not found): `host_monitor.sh` runs in every run.
12. Every chain result has n = 1 per scenario.

## 6. Dev chain runs for this review (user positions, `tests/dev/s5c_dev_v2.yaml`; results §5.22)
| Run | Drone | Hexapod | Outcome |
|---|---|---|---|
| d5 mini_cone, run 1 | FOUND 0.021 m, pad 0.024 m, touchdown 0.252 | record lost (script bug, fixed) | invalid |
| d5 mini_cone, run 2 | FOUND 0.026 m, pad 0.025 m, touchdown 0.249 | route through an unmapped wall -> dropped | FAILED_DROPPED (no false claim) |
| d6 mini_toolbox | NOT RUN | NOT RUN | waits for the route decision |

**New blocking item (13): the hexapod plans through unknown map cells.** After an early FOUND, the drone's map can
leave walls unmapped (d5: 20.5 % unknown, the C-D wall south of the door entirely unknown). The hexapod then plans
straight through them. Needs a decision (options in the summary to the user). Until it is fixed, any held-out target
found before the rooms in between are mapped can fail the same way.

Toolbox grasp (rig, after INC-2026-12-21-12): 7 cm 5/5 (results §5.21). mini_cone carry walk (rig, 1 m): 5/5 held.
