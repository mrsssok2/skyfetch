"""R15 / user 2026-12-22: PX4 and the simulator run on dedicated CPUs, separate from the detector / mission node (as
on a real drone, where PX4 has its own flight controller). Flag sim_cpu_pinning (default OFF): the run scripts start the
flight side (gz sim, PX4, XRCE agent, ev_bridge, clock/odometry bridge) under `taskset -c $SIM_CPUS` and the companion
side (mission_node incl. the detector, slam_toolbox, camera / scan / pose bridges, people_gt) under `taskset -c
$NODE_CPUS`, two DISJOINT sets."""
import re

import yaml

from skyfetch_core import REPO_ROOT

FLAGS = yaml.safe_load(open(REPO_ROOT / "config" / "flags.yaml"))


def test_flag_default_off():
    assert FLAGS["sim_cpu_pinning"] is False


def cpus(spec):
    out = set()
    for part in spec.split(","):
        a, _, b = part.partition("-")
        out |= set(range(int(a), int(b or a) + 1))
    return out


def lines(script, needle):
    return [ln for ln in (REPO_ROOT / "scripts" / script).read_text().splitlines() if needle in ln and "pgrep" not in ln]


def test_s3_run_pins_both_sides():
    s = (REPO_ROOT / "scripts" / "s3_run.sh").read_text()
    sim = re.search(r'SIM_CPUS=\$\{SIM_CPUS:-([\d,-]+)\}', s).group(1)
    node = re.search(r'NODE_CPUS=\$\{NODE_CPUS:-([\d,-]+)\}', s).group(1)
    assert cpus(sim).isdisjoint(cpus(node)) and len(cpus(sim)) >= 4 and len(cpus(node)) >= 4
    for needle in ("gz sim -s", "../bin/px4 -d", "MicroXRCEAgent", "ros2 run skyfetch_uav ev_bridge"):
        assert all("$PIN_SIM" in ln for ln in lines("s3_run.sh", needle)), needle
    for needle in ("ros2 run skyfetch_uav mission_node", "async_slam_toolbox_node", "skyfetch_uav people_gt"):
        assert all("$PIN_NODE" in ln for ln in lines("s3_run.sh", needle)), needle
    assert 'PIN_SIM=""' in s and 'PIN_NODE=""' in s          # off = no pinning (the old behaviour)


def test_safety_harness_and_chain_do_NOT_force_it_on():
    """INC-2026-12-22-13 (user 2026-12-22): the split stays available but OFF everywhere (accel timeouts)."""
    assert "SIM_CPU_PINNING=${CHAIN_CPU_PINNING:-false}" in (REPO_ROOT / "scripts" / "s5c_chain.sh").read_text()
    assert "SIM_CPU_PINNING=${SIM_CPU_PINNING:-false}" in (REPO_ROOT / "scripts" / "s7_safety.sh").read_text()
    import importlib.util
    spec = importlib.util.spec_from_file_location("fz", REPO_ROOT / "scripts" / "s7_freeze.py")
    fz = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fz)
    assert "sim_cpu_pinning" not in fz.FORCED


def test_safety_harness_and_chain_can_still_pin():
    s = (REPO_ROOT / "scripts" / "s7_safety.sh").read_text()
    for needle in ("gz sim -s", "../bin/px4 -d", "MicroXRCEAgent"):
        assert all("$PIN_SIM" in ln for ln in lines("s7_safety.sh", needle)), needle
    assert all("$PIN_NODE" in ln for ln in lines("s7_safety.sh", "ros2 run skyfetch_uav mission_node"))
