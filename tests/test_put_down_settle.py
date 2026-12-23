"""S7 m01 run 2 (no incident: the signal is NOT valid in Gazebo, see skyfetch_core/settle.py): the can was put down while swinging and tipped over. Flag put_down_settle: wait
until the wrist-camera swing signal settles (config fetch_chain settle_*) before the slow descent and release."""
import math

import numpy as np
import yaml

from skyfetch_core import REPO_ROOT
from skyfetch_core import settle as S

FLAGS = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))
CFG = yaml.safe_load(open(REPO_ROOT / "config" / "mission.yaml"))["fetch_chain"]
DEV = yaml.safe_load(open(REPO_ROOT / "tests" / "dev" / "s5c_dev_v1.yaml"))["scenarios"]


def test_flag_default_off_and_thresholds_set():
    assert FLAGS["put_down_settle"] is False
    for k in ("settle_offset_px", "settle_motion_px", "settle_window_s", "settle_timeout_s", "settle_descent_s"):
        assert CFG[k] > 0


def _frame(cx, cy, r=40):
    d = np.full((240, 320), 0.3)
    yy, xx = np.mgrid[0:240, 0:320]
    d[(xx - cx) ** 2 + (yy - cy) ** 2 <= r * r] = np.nan
    return d


def test_blank_centroid_follows_the_held_object():
    c = S.blank_centroid(_frame(170, 125))
    assert abs(c[0] - 170) < 1 and abs(c[1] - 125) < 1 and 0 < c[2] < 1
    assert S.blank_centroid(np.full((240, 320), 0.3)) is None


def test_decaying_swing_settles_only_when_small_and_still():
    m = S.SwingMeter((160, 120), CFG["settle_offset_px"], CFG["settle_motion_px"], CFG["settle_window_s"])
    t_settle = None
    for i in range(200):
        t = i * 0.1
        a = 30 * math.exp(-t / 2.0) * math.cos(2 * math.pi * 2.0 * t)
        m.add(t, S.blank_centroid(_frame(160 + a, 120)))
        if m.settled():
            t_settle = t
            break
    assert t_settle is not None and t_settle > 3.0          # not while the swing is large
    assert 30 * math.exp(-t_settle / 2.0) <= CFG["settle_motion_px"] * 1.5


def test_static_tilt_is_not_settled():
    m = S.SwingMeter((160, 120), CFG["settle_offset_px"], CFG["settle_motion_px"], CFG["settle_window_s"])
    for i in range(40):
        m.add(i * 0.1, S.blank_centroid(_frame(160 + 3 * CFG["settle_offset_px"], 120)))
    assert not m.settled()                                   # still but tilted in the grip


def _run(overrides, swing=True):
    from skyfetch_mock import chain as MC
    d1 = [s for s in DEV if s["id"] == "d1_can"][0]
    return MC.run_chain(d1, overrides=dict({"carry_mode": "walk", "held_check_fingers_first": True}, **overrides),
                        mock_swing=swing)


def test_chain_waits_for_the_swing_before_the_release():
    r = _run({"put_down_settle": True})
    ev = [e[1] for e in r["chain"]["events"]]
    assert "settled" in ev and ev.index("settled") < ev.index("put_down"), ev
    st = r["chain"]["settle"]
    assert st["waited_s"] > 1.0 and st["settled"] is True
    assert r["chain"]["result"] == "DELIVERED"


def test_chain_never_settling_is_logged_and_still_puts_down_slowly():
    r = _run({"put_down_settle": True}, swing="forever")
    ev = [e[1] for e in r["chain"]["events"]]
    assert "settle_timeout" in ev and "put_down" in ev
    assert r["chain"]["settle"]["settled"] is False


def test_flag_off_unchanged():
    r = _run({"put_down_settle": False})
    assert "settle" not in r["chain"] and r["chain"]["result"] == "DELIVERED"
