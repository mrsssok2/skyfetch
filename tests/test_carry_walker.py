"""INC-2026-12-21-07 fix (tests first): the carry walk sent /cmd_vel only every ~0.75 s of sim time (two blocking
`gz model -p` calls per loop), above the policy node's 0.5 s cmd_timeout, so the policy fell back to standing 330 times
in the d1 carry (0.0098 m/s). CarryWalker separates the two: poses arrive whenever they arrive (odometry topic), the
command is re-published on a fast sim-time timer, and a stale pose stops the robot instead of walking blind."""
import re
from pathlib import Path

from skyfetch_core.carry_walker import CarryWalker

ROOT = Path(__file__).resolve().parents[1]


def policy_cmd_timeout():
    src = (ROOT / "ros2_ws/src/gurdy_policy/gurdy_policy/policy_node.py").read_text()
    return float(re.search(r'declare_parameter\("cmd_timeout", ([\d.]+)\)', src).group(1))


def test_publish_period_is_well_inside_the_policy_cmd_timeout():
    w = CarryWalker([(0, 0), (1, 0)], speed=0.08, yaw_hold=0.0)
    assert w.period_s <= policy_cmd_timeout() / 4


def test_commands_go_out_every_tick_even_when_poses_are_slow():
    w = CarryWalker([(0, 0), (1, 0)], speed=0.08, yaw_hold=0.0, pose_max_age_s=1.0)
    sent, t, x = [], 0.0, 0.0
    w.on_pose(0.0, x, 0.0, 0.0)
    while t < 5.0:
        t = round(t + w.period_s, 6)
        if abs(t / 0.75 - round(t / 0.75)) < 1e-6:            # a pose every 0.75 s (the d1 loop rate)
            x += 0.06
            w.on_pose(t, x, 0.0, 0.0)
        sent.append((t, w.tick(t)))
    gaps = [b[0] - a[0] for a, b in zip(sent, sent[1:])]
    assert max(gaps) <= w.period_s + 1e-9
    assert all(c[0] > 0.07 for _, c in sent)                 # walking all the time, never a fallback to stand


def test_a_stale_pose_stops_the_walk():
    w = CarryWalker([(0, 0), (1, 0)], speed=0.08, yaw_hold=0.0, pose_max_age_s=0.3)
    w.on_pose(0.0, 0.0, 0.0, 0.0)
    assert w.tick(0.1)[0] > 0
    assert w.tick(0.5) == (0.0, 0.0, 0.0) and w.stale_ticks == 1


def test_done_at_the_end_and_the_speed_cap_holds():
    w = CarryWalker([(0, 0), (0.5, 0)], speed=0.08, yaw_hold=0.0)
    w.on_pose(1.0, 0.49, 0.0, 0.0)
    assert w.tick(1.0) == (0.0, 0.0, 0.0) and w.done
    import pytest
    with pytest.raises(ValueError):
        CarryWalker([(0, 0), (1, 0)], speed=0.081, yaw_hold=0.0)


def test_the_walk_stops_as_soon_as_the_fingers_close():
    """INC-2026-12-21-09: in d2 the extinguisher dropped 58 s into the carry and the robot walked on for ~890 s."""
    w = CarryWalker([(0, 0), (2, 0)], speed=0.08, yaw_hold=0.0)
    w.on_pose(0.0, 0.0, 0.0, 0.0)
    w.on_fingers(0.0, held=True)
    assert w.tick(0.05)[0] > 0
    w.on_fingers(0.1, held=False)
    assert w.tick(0.15) == (0.0, 0.0, 0.0) and w.aborted and w.done
