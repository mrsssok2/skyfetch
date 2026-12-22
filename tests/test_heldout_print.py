"""HELDOUT=true output never shows the scenario (user 2026-12-22): a fake report full of scenario details (distinctive
coordinates, class + colour names, free-text reasons with positions) prints none of them."""
import json

from skyfetch_core import heldout_print as HP
from skyfetch_core import object_models as OM

SECRET_NUMS = ["6.123", "4.987", "2.345", "3.456", "7.111"]
FAKE = {"id": "m01", "expect": "FETCHED", "reported": "FAILED_LIDAR_STOP", "pass": False,
        "reasons": ["reported FAILED_LIDAR_STOP", "target not in the home zone (6.123, 4.987)"], "false_claim": False,
        "drone": {"result": "FOUND", "target": {"true_xy": [6.123, 4.987], "estimate_xy": [6.111, 4.98], "error_m": 0.0142,
                                                "class": "mini_toolbox", "color": "orange"},
                  "landing_err_m": 0.031, "touchdown_mps": 0.249, "contacts": 0, "sim_s": 101.2,
                  "uav_ugv": {"min_airborne": [1.9, 2.345, "EXPLORE_GO"]}, "ram": {"wsl_used_peak_mb": "2500"},
                  "detections": {"false": 12, "false_by_class": {"traffic_cone": 7}},
                  "safety_stop": None},
        "hexapod": {"result": "FAILED_LIDAR_STOP", "why": "own lidar: obstacle at 3.456,7.111 near the mannequin",
                    "target_final": {"xy": [3.456, 7.111]}},
        "sim_total_s": 300.4}


def test_line_has_no_scenario_details():
    line = HP.mission_line("m01", 2, json.loads(json.dumps(FAKE)))
    for s in SECRET_NUMS:
        assert s not in line
    words = set()
    for cls, cols in OM.SMALL.items():
        words |= {cls, *cols}
    words |= set(OM.LARGE) | {"mannequin", "orange", "lidar:"}
    low = line.lower()
    for w in words:
        assert w not in low, w
    assert "m01 run2 FAIL" in line and "hexapod=FAILED_LIDAR_STOP" in line and "est_err_m=0.014" in line


def test_free_text_codes_are_mapped_not_copied():
    assert HP._reason_codes(["target not in the home zone (6.123, 4.987)"]) == ["NOT_HOME"]
    assert HP._code("own lidar: obstacle at 3.4,7.1") == "OTHER"


def test_unreadable_report_prints_only_the_id(tmp_path, capsys):
    p = tmp_path / "r.json"
    p.write_text("{broken")
    assert HP.main(["m02", "1", str(p)]) == 1
    assert capsys.readouterr().out.strip() == "m02 run1 FAIL reported=NO_REPORT"


def test_chain_script_quiet_mode_guards():
    """HELDOUT=true in s5c_chain.sh: freeze check first, inner run to a file, only heldout_print on stdout."""
    from skyfetch_core import REPO_ROOT
    s = (REPO_ROOT / "scripts" / "s5c_chain.sh").read_text()
    i = s.index('if [ "${HELDOUT:-false}" = true ]')
    block = s[i:s.index("\nfi", i)]
    assert "s7_freeze.py check" in block and "exit 2" in block
    assert '> "$tmp" 2>&1' in block
    assert "skyfetch_core.heldout_print" in block
    assert block.index("s7_freeze.py check") < block.index("_HELDOUT_INNER=1")


def test_safety_script_freeze_guard():
    from skyfetch_core import REPO_ROOT
    s = (REPO_ROOT / "scripts" / "s7_safety.sh").read_text()
    assert 'if [ "${HELDOUT:-false}" = true ]; then' in s and "s7_freeze.py check" in s
    assert s.index("s7_freeze.py check") < s.index("gpu_lock_acquire")
