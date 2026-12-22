"""Gazebo safety harness set-up files (dev safety suite only; never held-out before S7)."""
import importlib.util
import json

from skyfetch_core import REPO_ROOT

spec = importlib.util.spec_from_file_location("cs", REPO_ROOT / "scripts" / "s7_case_setup.py")
CS = importlib.util.module_from_spec(spec)
spec.loader.exec_module(CS)
DEV = REPO_ROOT / "tests" / "dev" / "safety_dev_v1.yaml"


def test_ids_and_quiet_stdout(tmp_path, capsys):
    import yaml
    suite = yaml.safe_load(open(DEV))
    ids = CS.gazebo_ids(suite)
    assert ids and all(isinstance(i, str) for i in ids)
    c = suite["cases"][0]
    CS.main([str(DEV), c["id"], str(tmp_path / "c")])
    assert capsys.readouterr().out.strip() == c["id"]               # nothing about the scenario on stdout
    st = json.loads((tmp_path / "c" / "start.json").read_text())
    assert st["uav"]["x"] == c["start"]["uav"]["x"]
    rows = (tmp_path / "c" / "spawn.tsv").read_text().splitlines()
    assert rows[0].startswith("hexapod_proxy\t")
    for r in rows:
        assert r.split("\t")[1].endswith("model.sdf")


def test_every_model_referenced_exists(tmp_path):
    import yaml
    for c in yaml.safe_load(open(DEV))["cases"]:
        CS.setup(c, tmp_path / c["id"])
        for r in (tmp_path / c["id"] / "spawn.tsv").read_text().splitlines():
            f = r.split("\t")[1].replace("/home/ubuntu/skyfetch", str(REPO_ROOT))
            assert (REPO_ROOT / f).exists() or __import__("os").path.exists(f), f
