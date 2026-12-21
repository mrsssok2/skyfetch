# S4: offline detection study + low-obstacle layer (2026-12-21)

User decisions 2026-12-21 (design.md §12.15), items 1 and 2.

## 1. Offline detection study (dev frames only)
**Kind of evidence:** GAZEBO rig run 2 (`results/s4/rig2_20261221T081613`, camera-only rig, no PX4) saving every RGB + depth frame. Detector runs OFFLINE on the saved frames in the container (onnxruntime 1.20.1, as in flight).
**n = 471 frames** (482 viewpoints = the 241 of rig run 1 at body heights 1.0 and 0.8 m; 11 timed out). The user's dev objects (`tests/dev/s4_dev_v1.yaml`), scored with the same ground truth and matching as rig run 1 (`skyfetch_core/s4_eval.py`).

**Variants**
- full frame vs **2x2 tiling** (`skyfetch_core/tiling.py`: 4 overlapping 180x135 tiles letterboxed into the 256x320 input, objects ~1.8x larger; merged with the full frame by class-aware NMS);
- confidence 0.35 (baseline) / 0.25 / 0.15. The model runs once at 0.10; the higher thresholds are exact filters of that.

### Recall at 1.0 m (hits / visible)

| Variant | small_box | can | mini_extinguisher | mini_cone | mini_toolbox | chair |
|---|---|---|---|---|---|---|
| **full, 0.35 (before)** | **5/26 (19 %)** | 10/21 (48 %) | 12/28 (43 %) | 22/29 (76 %) | 36/45 (80 %) | 28/45 (62 %) |
| full, 0.25 | 8/26 | 11/21 | 12/28 | 23/29 | 36/45 | 28/45 |
| full, 0.15 | 9/26 | 15/21 | 15/28 | 24/29 | 36/45 | 28/45 |
| **tiled, 0.35** | **25/26 (96 %)** | 19/21 (90 %) | 27/28 (96 %) | 27/29 (93 %) | 38/45 (84 %) | 28/45 (62 %) |
| tiled, 0.25 | 25/26 | 19/21 | 27/28 | 27/29 | 38/45 | 28/45 |
| tiled, 0.15 | 25/26 | 20/21 | 27/28 | 27/29 | 38/45 | 28/45 |

### Recall at 0.8 m

| Variant | small_box | can | mini_extinguisher | mini_cone | mini_toolbox | chair |
|---|---|---|---|---|---|---|
| full, 0.35 | 12/29 | 13/21 | 11/28 | 19/28 | 26/41 | 11/26 |
| tiled, 0.35 | 26/29 | 20/21 | 27/28 | 24/28 | 30/41 | 11/26 |

### False positives per frame (all classes / small classes), position error, colour

| Variant | FP / frame | Small-class FP / frame | Position error median (m) | Colour |
|---|---|---|---|---|
| h1.0 full 0.35 | 0.423 | 0.071 | 0.023 | 85/85 |
| h1.0 tiled 0.35 | 1.117 | 0.226 | 0.023 | 136/136 |
| h1.0 tiled 0.25 | 1.414 | 0.310 | 0.023 | 136/136 |
| h0.8 tiled 0.35 | 0.879 | 0.276 | 0.023 | 127/127 |

- h1.0 tiled 0.35 false positives by class: traffic_cone 122, box 40, chair 37, can 22, mini_toolbox 12, mini_cone 11, toolbox 10, mini_extinguisher 7, **small_box 2**, fire_extinguisher 2, **mannequin 2**.

### Detector time per frame (container, n = 471)

| Mode | Median | p95 |
|---|---|---|
| Full | 34.9 ms | 50.3 ms |
| Tiled (full + 4 tiles) | 210.9 ms | 291.7 ms |

### Findings
- **Tiling is what helps.** At 1.0 m and the same 0.35 threshold:
  - small_box 19 % → 96 %;
  - can 48 → 90 %;
  - mini_extinguisher 43 → 96 %;
  - mini_cone 76 → 93 %;
  - position error and colour unchanged.
- A lower threshold alone helps much less (small_box 35 % at 0.15) and adds false positives.
- **0.8 m height does not help with tiling** and is worse for the larger objects (toolbox, chair) in view. It also conflicts with the chair finding.
- **Cost of tiling:**
  - false positives ~2.6x (mostly large classes on walls);
  - small-class false positives 0.071 → 0.226 per frame (only 2 small_box);
  - 6x detector time (211 ms: fine at the mission's 2 Hz camera rate, too slow for 5 Hz).
- **Not measured:** whether tiled false positives can be confirmed into a wrong FOUND. That needs the asked colour + 3 hits within 0.3 m; it is S4b's question.
- **Watch item:** 2 mannequin false detections. People handling must not rely on the detector alone.
- Rig run 1's slow RTF (0.065) did NOT reproduce: rig run 2 idle 0.999, while moving 0.863. Cause still unknown.

## 2. Low-obstacle layer (flag `low_obstacle_layer`, default OFF; MOCK + host tests only, NOT RUN in Gazebo)
- `skyfetch_core/low_obstacles.py`: depth image → points. gurdy3's `depth_to_points` + RANSAC `fit_floor` copied (provenance) → lean-corrected height above the fitted floor → 0.1 m cells. A cell needs 2 frames; it is cleared when seen through.
- The layer **records** everything between the floor and the lidar plane.
- A cell **blocks** planning only if something there is taller than cruise altitude − gear 0.25 − margin 0.2 = **0.55 m**. This is my reading of the decision; see the report.
- Depth points in or next to a lidar wall cell are left to the lidar.
- **Two mock failures on the way** (fixed before any Gazebo time):
  - wall faces quantised one cell in front of the wall: not the cause after all;
  - **a 5 cm small_box next to door A-B's exit point closed the door**, and the search ended SEARCH_INCOMPLETE. This led to the block height.

### Tests (host + MOCK)
- chair marked from a normal view (seen up to 0.84 m; a 4 px stride skips the top cm of its 4 cm back);
- boxes of 0.77 / 0.9 / 1.1 m block; 0.05 / 0.12 m recorded but not blocking;
- open floor stays clean with ±5° lean;
- a removed obstacle is cleared;
- with the flag, planning blocks the chair; without it, not.

### Mock mission, chair on the drone's path (2.3, 1.45)

| Layer | Closest approach to the chair back | Result |
|---|---|---|
| Off | 0.000 m (flies over it) | NOT_FOUND |
| On | **0.598 m** | NOT_FOUND, pad 0.089 m |

- A chair 0.35 m from door A-B's approach (2.9, 1.45) honestly blocks that door while room D is unmapped. The result is SEARCH_INCOMPLETE (never NOT_FOUND).

### Checks
- 214 host tests.
- Mock dev 3/3 with all S3 flags + the layer; safety dev 13/14 (s12 known).

### Not run
- The layer in Gazebo (needs the camera drone + depth bridge in `s3_run.sh`: S4b wiring).
- The chair's real effect on the lidar map / contacts.
