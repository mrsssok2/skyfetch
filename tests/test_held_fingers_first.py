"""INC-2026-12-22-11 (d2 final run): the extinguisher was HELD at home (fingers matched its width) but the wrist-view
rule 'centre mostly blank' failed on the tilted held object -> FAILED_DROPPED, no put-down. Fix (user 2026-12-22, flag
held_check_fingers_first): the finger-width match (class tolerance) is the main evidence; the wrist camera is used only
to detect an object LYING ON THE FLOOR near the gripper (points 0.8-2 cm above the fitted floor, within 0.2 m of the
camera's floor projection, >= FLOOR_OBJ_MIN_PTS) = dropped. Band and count dev-chosen on the rig frames (cone drops
2319-4152 points, held / empty frames 0-59)."""
import numpy as np
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import held_check as HC


def test_flag_default_off():
    assert yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))["held_check_fingers_first"] is False


def test_rule():
    assert HC.decide_fingers_first("mini_extinguisher", [0.0245, 0.0244], 0)["held"] is True      # d2: held + tilted
    assert HC.decide_fingers_first("mini_extinguisher", [0.0245, 0.0244], 3000)["held"] is False  # something on the floor
    assert HC.decide_fingers_first("mini_cone", [0.0, 0.0], 0)["held"] is False                   # fingers closed
    assert HC.decide_fingers_first("mini_cone", [0.0108, 0.0108], 0)["held"] is False             # closed on the cone top
    assert HC.decide_fingers_first("can", [0.033, None], 0)["held"] is False                       # unknown finger
    assert HC.FLOOR_OBJ_MIN_PTS > 59 and HC.FLOOR_OBJ_MIN_PTS < 2319


def test_floor_object_counter_on_synthetic_frames():
    """Flat floor 0.15 m below a downward camera (at the robot's real ground height): ~0 points in the band; a
    1.5 cm-high box lying on it: many."""
    from skyfetch_core import grasp_topdown as T_
    from skyfetch_core import wrist_sim as WS
    _, robot = T_.load()
    gz = T_.A.ground_z(robot)
    T = np.eye(4)
    T[:3, :3] = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]])   # optical z = base -z (looking down)
    T[:3, 3] = [-0.25, 0.0, gz + 0.15]
    floor = WS.render(T, [], gz)
    assert HC.floor_object_points(floor, WS.intrinsics(), T) < 20
    box = WS.render(T, [{"box": (-0.23, -0.19, -0.02, 0.02, gz, gz + 0.015)}], gz)
    assert HC.floor_object_points(box, WS.intrinsics(), T) > HC.FLOOR_OBJ_MIN_PTS


def test_replay_on_every_saved_frame_never_misses_a_drop():
    """scripts/held_check_replay.py: 0 FALSE_HELD for fingers-first on all saved frames / traces (skipped without the
    git-ignored results/)."""
    import glob
    import subprocess
    import sys
    import pytest
    if not glob.glob(str(REPO_ROOT / "results" / "s5a" / "grasp_walk_*")):
        pytest.skip("results/ not on this machine")
    r = subprocess.run([sys.executable, "-W", "ignore", str(REPO_ROOT / "scripts" / "held_check_replay.py")],
                       capture_output=True, text=True, cwd=REPO_ROOT, timeout=600)
    assert r.returncode == 0, r.stdout[-2000:]
    assert '"FALSE_HELD": 0' in r.stdout
