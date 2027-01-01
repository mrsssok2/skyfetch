"""DEMO ONLY film (flags demo_film, demo_detector_frames, box_native_exec): follow-camera math, timelines from the run's
own logs, composition, the editor's cut list / stills on a fake run, the detector frame sink, the render-only camera
model, the native-exec process-group cleanup, and that everything is off by default."""
import json
import re
import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import yaml

from skyfetch_core import film as F
from skyfetch_core import flags as FL

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/demo_film"))
import edit as E  # noqa: E402

PIL = pytest.importorskip("PIL")
from PIL import Image  # noqa: E402


def test_flags_exist_and_off():
    f = yaml.safe_load(FL.FLAGS_PATH.read_text())
    for k in ("demo_film", "demo_detector_frames", "box_native_exec"):
        assert f[k] is False


def test_scripts_default_off():
    s3 = (ROOT / "scripts/s3_run.sh").read_text()
    hx = (ROOT / "scripts/s5c_hexapod.sh").read_text()
    ch = (ROOT / "scripts/s5c_chain.sh").read_text()
    assert '"${DEMO_FILM:-false}" = true' in s3 and '"${DEMO_FILM:-false}" = true' in hx
    assert '"${DEMO_DET_FRAMES:-false}" = true' in s3
    assert "DEMO_FILM=${DEMO_FILM:-false}" in ch and "DEMO_DET_FRAMES=${DEMO_DET_FRAMES:-false}" in ch
    for s in (s3, hx):
        assert '"${BOX_NATIVE:-false}" = true' in s
    node = (ROOT / "ros2_ws/src/skyfetch_uav/skyfetch_uav/mission_node.py").read_text()
    assert 'declare_parameter("demo_detector_frames", False)' in node


def test_look_at_points_camera_x_at_target():
    cam, tgt = (1.0, -0.4, 4.2), (1.0, 1.0, 0.3)
    q = F.look_at(cam, tgt)
    assert abs(sum(c * c for c in q) - 1) < 1e-9
    fwd = F.rotate(q, (1.0, 0.0, 0.0))
    d = np.subtract(tgt, cam)
    d /= np.linalg.norm(d)
    assert np.allclose(fwd, d, atol=1e-9)
    left = F.rotate(q, (0.0, 1.0, 0.0))
    assert abs(left[2]) < 1e-9                     # roll 0: the image horizon stays level


def test_follow_smooths_and_stays_above_walls():
    f = F.Follow()
    f.update(1.0, 1.0, 0.0)
    f.update(5.0, 1.0, F.SMOOTH_TAU_S)             # one time constant: 63 % of the way
    assert abs(f.x - (1 + 4 * (1 - math.exp(-1)))) < 1e-9
    for _ in range(200):
        f.update(20.0, -20.0, 0.1)
    (x, y, z), _ = f.pose()
    assert (x, y) == (F.BOUNDS[1], F.BOUNDS[2])
    assert z > 2.5 + 1.0                           # above the 2.5 m walls


def test_timelines_from_logs():
    ex = {"state_log": [[64.3, "TAKEOFF"], [82.5, "EXPLORE_PLAN"], [82.55, "EXPLORE_GO"], [94.6, "CONFIRM"],
                        [97.4, "RETURN"], [100.2, "LAND_APPROACH"], [100.5, "LANDING"], [114.4, "DONE"]]}
    dt = F.drone_timeline(ex)
    assert [l for _, l in dt].count("Drone: explore + map (lidar)") == 1
    assert F.label_at(dt, 90.0) == "Drone: explore + map (lidar)"
    assert F.label_at(dt, 10.0) is None
    hx = {"chain": {"result": "FETCHED", "phases": [{"phase": "nav_out", "start_s": 20.0, "sim_s": 40.0},
                                                    {"phase": "carry", "start_s": 60.0, "sim_s": 30.0}]}}
    ht = F.hexapod_timeline(hx)
    assert "teleport" in ht[0][1] and "real walking" in ht[1][1]
    assert ht[-1] == (90.0, "Hexapod: FETCHED")
    with pytest.raises(ValueError):
        F.hexapod_timeline({"chain": {"phases": [{"phase": "carry", "sim_s": 3}]}})


def test_fetch_chain_phase_has_start():
    src = (ROOT / "skyfetch_core/fetch_chain.py").read_text()
    assert '"start_s": round(t0, 2)' in src


def test_compose_and_card_sizes():
    main = Image.new("RGB", (1280, 720), (90, 90, 90))
    ins = F.draw_boxes(Image.new("RGB", (320, 240)), [{"box": [10, 20, 60, 90], "name": "can", "colour": "yellow", "score": 0.81}])
    out = F.compose(main, "Drone: take-off", 64.0, 2.0, inset=ins)
    assert out.size == (1280, 720)
    assert out.getpixel((10, 10)) != (90, 90, 90)          # banner drawn
    assert F.card((1280, 720), ["a", "b"]).size == (1280, 720)


def _fake_run(tmp: Path, suite="s5c_dev_v1"):
    run = tmp / "d1_can_fake"
    for d in ("drone/film", "drone/film_det", "hexapod/film"):
        (run / d).mkdir(parents=True)
    (run / "scenario.yaml").write_text(yaml.safe_dump({"suite": suite, "world": "skyfetch_lab", "scenarios": [
        {"id": "d1_can", "ask": {"class": "can", "color": "yellow"}}]}))
    (run / "drone/explore.json").write_text(json.dumps({"state_log": [[10.0, "TAKEOFF"], [15.0, "EXPLORE_GO"],
                                                                      [20.0, "LANDING"], [25.0, "DONE"]],
                                                        "px4_landed_at": 24.0}))
    (run / "hexapod/hexapod.json").write_text(json.dumps({"chain": {"result": "FETCHED", "events": [[33.0, "grasped", ""]],
        "phases": [{"phase": "nav_out", "start_s": 30.0, "sim_s": 2.0}, {"phase": "grasp", "start_s": 32.0, "sim_s": 2.0},
                   {"phase": "carry", "start_s": 34.0, "sim_s": 4.0}]}}))
    for t in np.arange(5.0, 30.0, 1 / 15):
        Image.new("RGB", (64, 36), (0, 0, 200)).save(run / f"drone/film/{t:010.3f}.jpg")
    for t in np.arange(28.0, 42.0, 1 / 15):
        Image.new("RGB", (64, 36), (0, 200, 0)).save(run / f"hexapod/film/{t:010.3f}.jpg")
    rows = []
    for t in (12.0, 16.0):
        n = f"det_{t:010.3f}.jpg"
        Image.new("RGB", (320, 240)).save(run / "drone/film_det" / n)
        rows.append({"t": t, "file": n, "boxes": [{"box": [1, 2, 30, 40], "name": "can", "colour": "yellow", "score": t / 20}]})
    (run / "drone/film_det/detections.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
    return run


def test_editor_cut_list_and_stills(tmp_path):
    run = _fake_run(tmp_path)
    ex, hx, dtl, htl, dseg, hseg = E.plan(run, 2.0)
    assert dseg[0][0] == pytest.approx(8.0) and dseg[-1][0] <= 27.0 + 1e-9     # take-off - 2 s .. landed + 3 s
    assert hseg[0][0] == pytest.approx(28.0) and hseg[-1][0] <= 41.0 + 1e-9
    assert all(F.stamp_of(f.name) <= t + 1e-9 for t, f in dseg)                # never a frame from the future
    dets = F.read_det_log(run / "drone/film_det/detections.jsonl")
    out = tmp_path / "out"
    out.mkdir()
    st = E.stills(run, out, ex, hx, dtl, htl, dseg, hseg, dets, [d["t"] for d in dets], 2.0)
    assert set(st) == {"takeoff", "yolo", "grasp", "carry"}
    assert st["yolo"] == 16.0                                                   # most confident box of the ask
    assert Image.open(out / "still_yolo.jpg").size == (640, 480)


def test_editor_refuses_non_dev_suite(tmp_path):
    run = _fake_run(tmp_path, suite="mission_v1")
    with pytest.raises(SystemExit):
        E.plan(run, 2.0)


def test_frame_sink(tmp_path):
    from skyfetch_core.perception import FrameSink
    s = FrameSink(str(tmp_path / "det"))
    s(12.5, np.zeros((240, 320, 3), np.uint8), [{"box": (1.0, 2.0, 3.0, 4.0), "name": "can", "colour": None, "score": 0.5}])
    row = json.loads((tmp_path / "det/detections.jsonl").read_text())
    assert row == {"t": 12.5, "file": "det_000012.500.jpg", "boxes": [{"box": [1.0, 2.0, 3.0, 4.0], "name": "can",
                                                                       "colour": None, "score": 0.5}]}
    assert (tmp_path / "det" / row["file"]).exists()


def test_film_camera_is_render_only():
    m = ET.parse(ROOT / "sim/models/film_camera/model.sdf").getroot()
    assert m.find(".//visual") is None and m.find(".//collision") is None
    assert m.find(".//link/gravity").text == "false"
    s = m.find(".//sensor")
    assert s.get("type") == "camera" and s.find("topic").text == "film/image"


def test_native_cleanup_stops_only_its_groups(tmp_path):
    lib = ROOT / "scripts/lib_native.sh"
    other = subprocess.Popen(["sleep", "60"])
    try:
        r = subprocess.run(["bash", "-c", f"""
            source {lib}
            NATIVE_PGIDS={tmp_path}/pg.txt; : > $NATIVE_PGIDS
            setsid bash -c 'sleep 60 & sleep 60' > /dev/null 2>&1 < /dev/null & echo $! >> $NATIVE_PGIDS
            sleep 0.5; pg=$(cat $NATIVE_PGIDS)
            n0=$(pgrep -g $pg | wc -l); native_cleanup; n1=$(pgrep -g $pg | wc -l || true)
            echo $n0 $n1"""], capture_output=True, text=True, timeout=30)
        n0, n1 = map(int, r.stdout.split())
        assert n0 >= 2 and n1 == 0
        assert other.poll() is None                    # a process it did not start is untouched
    finally:
        other.kill()



def test_box_limits_and_upload(tmp_path):
    import base64
    import tarfile
    sys.path.insert(0, str(ROOT / "tools/demo_film"))
    import box as B
    assert B.HARD_MAX_USD == 1.20
    assert B.minutes_for(0.40, 1.20) == int((1.20 - B.MARGIN_USD) / 0.40 * 60)      # 165 min
    assert B.minutes_for(0.10, 1.20) == B.MAX_MINUTES
    assert B.minutes_for(0.40, 1.20) * 0.40 / 60 <= 1.20 - B.MARGIN_USD
    with pytest.raises(B.Stop):
        B.minutes_for(0.0, 1.2)
    cmd = B.start_command(30, "ssh-ed25519 AAAA test")
    s = base64.b64decode(cmd.split()[1]).decode()
    assert "sleep 1800" in s and "destroy instance $CONTAINER_ID" in s
    assert "vast_api_key" not in s
    if not all((ROOT / w).exists() for w in B.WEIGHTS):
        pytest.skip("weights not on this machine")
    t = B.upload_tar(tmp_path / "up.tgz")
    names = tarfile.open(t).getnames()
    assert not any(n.startswith("skyfetch/heldout/") for n in names)
    assert not any(n.startswith("skyfetch/results/") or n.endswith(".env") for n in names)
    assert "skyfetch/tools/demo_film/box_setup.sh" in names and "skyfetch/models/detector/det_v32_s.onnx" in names
    assert len((tmp_path / "weights.sha256").read_text().split("\n")) == 3


def test_box_home_check(tmp_path):
    sys.path.insert(0, str(ROOT / "tools/demo_film"))
    import box as B
    remote = tmp_path / "remote"
    for d in ("out/film", "results/s5c/d1/drone/film"):
        (remote / d).mkdir(parents=True)
    (remote / "out/film/demo_film.gif").write_bytes(b"GIF89a-1")
    (remote / "results/s5c/d1/drone/film/0000064.000.jpg").write_bytes(b"x" * 10)

    class FakeBox:                                   # ssh = bash on this machine, over the 'remote' folder
        def ssh(self, cmd, timeout=600):
            cmd = cmd.replace("/workspace/out", str(remote / "out")).replace("/workspace/skyfetch/results", str(remote / "results"))
            return subprocess.run(["bash", "-c", cmd.replace("/tmp/v", str(tmp_path / "v"))], capture_output=True, text=True)

    out = tmp_path / "home"
    out.mkdir()
    subprocess.run(["cp", "-r", str(remote / "out"), str(out / "box_out")], check=True)
    subprocess.run(["cp", "-r", str(remote / "results"), str(out / "box_results")], check=True)
    ok, why = B.verify(FakeBox(), out)
    assert ok, why
    assert "2 files home" in why and "1 film files" in why
    (out / "box_out/film/demo_film.gif").write_bytes(b"GIF89a-2")        # same size, other content
    assert not B.verify(FakeBox(), out)[0]
    (out / "box_results/s5c/d1/drone/film/0000064.000.jpg").unlink()
    ok, why = B.verify(FakeBox(), out)
    assert not ok and "missing" in why


def test_box_pick_and_projection():
    sys.path.insert(0, str(ROOT / "tools/demo_film"))
    import box as B
    live = [{"id": 1, "dph_total": 0.164, "cpu_name": "Xeon E5-2673 v4", "geolocation": "California, US"},
            {"id": 2, "dph_total": 0.20, "cpu_name": "AMD Ryzen 9 7950X 16-Core", "geolocation": "China, CN"},
            {"id": 3, "dph_total": 0.25, "cpu_name": "AMD Ryzen 9 5950X", "geolocation": "Texas, US"},
            {"id": 5, "dph_total": 0.55, "cpu_name": "AMD Ryzen 9 9950X", "geolocation": "Ohio, US"}]
    assert B.pick(live, 1)["id"] == 1                      # 5000 series no longer counts; CN / > $0.50 excluded
    live.append({"id": 4, "dph_total": 0.173, "cpu_name": "AMD Ryzen 5 7500F 6-Core Processor", "geolocation": "France, FR"})
    assert B.pick(live, 1)["id"] == 4
    assert B.pick(live[:1], 9) is None
    ok, _ = B.projection_fits({"try_wall_s": 1800}, 3600, 180)   # 60 + 60 + 10 + 15 = 145 min
    assert ok
    ok, why = B.projection_fits({"try_wall_s": 3000}, 3600, 180)
    assert not ok and "vs 180 min" in why
    assert not B.projection_fits({"drone_rtf": 0.9}, 0, 180)[0]


def test_projection_rtf_from_frames(tmp_path):
    import os
    sys.path.insert(0, str(ROOT / "tools/demo_film"))
    import project as P
    f = tmp_path / "film"
    f.mkdir()
    for i in range(200):                                   # 0.5 s sim per 1 s wall -> RTF 0.5
        p = f / f"{100 + 0.5 * i:010.3f}.jpg"
        p.write_bytes(b"x")
        os.utime(p, (1000 + i, 1000 + i))
    r, n = P.rtf(f)
    assert n == 200 and r == pytest.approx(0.5)


def test_box_setup_order():
    """INC-2027-01-01-01/-02: rsync + the host-EGL check before the big install; the whole workspace is built."""
    s = (ROOT / "tools/demo_film/box_setup.sh").read_text()
    i_rsync, i_egl, i_apt = s.index("apt_try rsync"), s.index("nvidia_gl || {"), s.index("apt_try ros-jazzy-ros-gz")
    assert i_rsync < i_egl < i_apt
    assert "nv.run" not in s                                  # no driver download: host EGL only
    assert "--packages-select gurdy_description gurdy_control gurdy_policy skyfetch_bringup skyfetch_uav" in s
    assert s.index("render_test.sh") < s.index("PX4 SITL build")


def test_gz_ip_loopback():
    """INC-2027-01-01-03: gz-transport on loopback on the box (as SubVLA)."""
    assert "GZ_IP=127.0.0.1" in (ROOT / "scripts/lib_native.sh").read_text()
    assert "GZ_IP=127.0.0.1" in (ROOT / "tools/demo_film/render_test.sh").read_text()
    assert "LIMIT_S:-180" in (ROOT / "tools/demo_film/render_test.sh").read_text()


def test_box_run_values():
    """INC-2027-01-01-04: DOUBLE parameters get a decimal; INC-2027-01-01-05: the outcome is chain_report 'reported'."""
    s = (ROOT / "tools/demo_film/box_run.sh").read_text()
    assert re.search(r"DEV_EXPLORE_MAX_S=\d+\.\d+ ", s)
    chain_reads = [l for l in s.splitlines() if "chain_report.json" in l and "json.load" in l]
    assert chain_reads and all(".get('reported')" in l for l in chain_reads)
