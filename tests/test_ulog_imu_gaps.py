"""scripts/ulog_imu_gaps.py phase split (user 2026-12-21): IMU gaps per flight phase, search vs return/landing; the
split is the first RETURN / LAND_APPROACH / LANDING / AVOID_THEN_LAND state in the node's explore.json (sim time)."""
import importlib.util

from skyfetch_core import REPO_ROOT

spec = importlib.util.spec_from_file_location("ulog_imu_gaps", REPO_ROOT / "scripts" / "ulog_imu_gaps.py")
M = importlib.util.module_from_spec(spec)
spec.loader.exec_module(M)


def test_return_start_is_the_first_return_or_landing_state():
    states = [[1.0, "TAKEOFF"], [5.0, "EXPLORE_PLAN"], [40.0, "CONFIRM"], [42.5, "RETURN"], [50.0, "LANDING"]]
    assert M.return_start(states) == 42.5
    assert M.return_start([[1.0, "TAKEOFF"], [9.0, "LANDING"]]) == 9.0
    assert M.return_start([[1.0, "TAKEOFF"], [9.0, "EXPLORE_GO"]]) is None
    assert M.return_start(None) is None


def test_pyulog_is_imported_only_when_reading_a_log():
    assert not hasattr(M, "ULog")
