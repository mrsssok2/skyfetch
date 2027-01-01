#!/usr/bin/env python3
"""Laptop side of the README film on a rented Vast.ai box (user 2027-01-01: yes to renting for this film only, hard
limit $1.20; set up on the box, no image push). Approach follows subvla's scripts/vast_speed_test.py (commit 1721906):
own start command with a self-destroy clock + our own login service, a throwaway SSH key, the vastai CLI.
   box.py offers                      live prices of matching boxes + the account credit (nothing rented)
   box.py run --offer ID [--max-usd 1.20]   rent, upload, setup, smoke, film, download, destroy
The hard limit is enforced twice: (1) the box destroys ITSELF after minutes = (limit - margin) / price (works even if
this laptop shuts down); (2) this program reads the credit every minute and destroys the box when the spend reaches
the limit - margin. heldout/ is never uploaded. The key (~/.config/vastai/vast_api_key) is never printed or uploaded;
the box gets only Vast's own per-instance key (CONTAINER_API_KEY) for its self-destroy."""
import argparse
import base64
import hashlib
import json
import subprocess
import sys
import tarfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
VASTAI = ROOT / "results/tools/vast/bin/vastai"
HARD_MAX_USD = 1.20                       # the user's limit (2027-01-01)
MARGIN_USD = 0.10                         # stop this much before it (credit is read once a minute)
MAX_MINUTES = 180
IMAGE = "ros:jazzy-ros-base"
DISK = 70
QUERY = ("num_gpus=1 gpu_name in [RTX_4090,RTX_3090,RTX_4080,RTX_4080S,RTX_A5000,RTX_4070S] verified=true rentable=true "
         "reliability>0.98 direct_port_count>=1 inet_down>300 inet_up>100 cpu_cores_effective>=12 cpu_ram>=32 "
         "disk_space>=80 inet_down_cost<=0.01 inet_up_cost<=0.01")
WEIGHTS = ["models/detector/det_v32_s.onnx", "models/policy/terrain_dr2_15M.onnx"]
# early-check probe (user 2027-01-01): a real d1 drone phase of the laptop, for the hexapod's RTF probe on the box
PROBE_DIR = "results/s5c/d1_can_20261223T061720/drone"
PROBE_FILES = ["explore.json", "objects.tsv", "object_poses_end.txt", "gz_pose_end.txt", "scenario.yaml"]
EDIT_S, FINAL_COPY_S = 600, 900              # projection margins: the film edit, the last copy home + check
FAST_CPU = r"Ryzen (5|7|9) [79]\d{3}"             # user 2027-01-01 (update): Ryzen 7000/9000 only
FAST_MAX_DPH = 0.50
SSH = ["-o", "StrictHostKeyChecking=accept-new", "-o", "ConnectTimeout=15", "-o", "ServerAliveInterval=15",
       "-o", "ServerAliveCountMax=8", "-o", "BatchMode=yes"]


class Stop(Exception):
    pass


def vast(*args, raw=True):
    if not VASTAI.exists():
        raise Stop(f"vastai missing: python3 -m venv {VASTAI.parents[1]} && {VASTAI.parent}/pip install vastai")
    a = [str(x) for x in args]
    if raw:
        a.insert(a.index("--args") if "--args" in a else len(a), "--raw")
    p = subprocess.run([str(VASTAI), *a], capture_output=True, text=True, timeout=90)
    if p.returncode:
        raise Stop(f"vastai {a[0]} {a[1]}: exit {p.returncode}: {p.stderr.strip()[:300]}")
    return json.loads(p.stdout) if raw else p.stdout


def credit() -> float:
    return float(vast("show", "user")["credit"])


def minutes_for(dph: float, max_usd: float) -> int:
    """Self-destroy clock: the whole rent stays under max_usd - margin at this price (capped at MAX_MINUTES)."""
    if dph <= 0:
        raise Stop("price missing")
    return int(min(MAX_MINUTES, (max_usd - MARGIN_USD) / dph * 60))


def offers():
    rows = vast("search", "offers", QUERY, "--storage", DISK, "-o", "dph")
    return sorted(rows, key=lambda o: o["dph_total"])


def pick(live, wanted):
    """User 2027-01-01 (update): a faster-per-core box (Ryzen 7000/9000), outside China, up to $0.50/h wins;
    else the approved offer if still listed, else None."""
    import re
    fast = [o for o in live if re.search(FAST_CPU, o.get("cpu_name") or "") and o["dph_total"] < FAST_MAX_DPH
            and "CN" not in (o.get("geolocation") or "")]
    if fast:
        return min(fast, key=lambda o: o["dph_total"])
    return next((o for o in live if o["id"] == wanted), None)


def projection_fits(pj: dict, used_s: float, minutes: int):
    """Early check: time used so far + two full film tries + the edit + the last copy home must fit before the box's
    self-destroy clock. Missing RTF -> does not fit (never guess)."""
    t = pj.get("try_wall_s")
    if not t:
        return False, f"no projection ({pj})"
    need = used_s + 2 * t + EDIT_S + FINAL_COPY_S
    return need <= minutes * 60, (f"drone RTF {pj.get('drone_rtf')}, hexapod RTF {pj.get('hexapod_rtf')}, one try ~{t / 60:.0f} min; "
                                  f"used {used_s / 60:.0f} + 2 tries + edit + copy = {need / 60:.0f} min vs {minutes} min")


def describe(o) -> str:
    return (f"offer {o['id']}: {o['gpu_name']} {o.get('gpu_ram', 0) / 1024:.0f} GB, ${o['dph_total']:.3f}/h incl. {DISK} GB disk, "
            f"{o.get('cpu_name')} {o.get('cpu_cores_effective', 0):.0f} threads, RAM {o.get('cpu_ram', 0) / 1024:.0f} GB, "
            f"{o.get('geolocation')}, reliability {o.get('reliability2', o.get('reliability', 0)):.3f}, "
            f"net down/up {o.get('inet_down', 0):.0f}/{o.get('inet_up', 0):.0f} Mb/s, "
            f"traffic ${o.get('inet_down_cost', 0):.4f}/${o.get('inet_up_cost', 0):.4f} per GB")


def start_command(minutes: int, pubkey: str) -> str:
    s = f"""
(sleep {minutes * 60}; pip3 install -q --break-system-packages vastai; while true; do vastai destroy instance $CONTAINER_ID --api-key $CONTAINER_API_KEY -y; sleep 30; done) >/dev/null 2>&1 &
export DEBIAN_FRONTEND=noninteractive
mkdir -p /root/.ssh /run/sshd /workspace; echo '{pubkey}' >> /root/.ssh/authorized_keys; chmod 700 /root/.ssh; chmod 600 /root/.ssh/authorized_keys
for i in 1 2 3 4; do [ -x /usr/sbin/sshd ] || (apt-get update -qq && apt-get install -y -qq --no-install-recommends openssh-server python3-pip) 2>&1 | tail -3; [ -x /usr/sbin/sshd ] && break; sleep 5; done
ssh-keygen -A; echo "SKYFETCH login service starts"
/usr/sbin/sshd -D -e -o PasswordAuthentication=no -o PermitRootLogin=prohibit-password; sleep infinity
"""
    return f"echo {base64.b64encode(s.encode()).decode()} | base64 -d | bash"


def upload_tar(path: Path) -> Path:
    """Files of the working tree (tracked + new, not git-ignored) (no heldout/, no results/) + the two weight files + their sha256 list."""
    files = [f for f in subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split()
             if not f.startswith("heldout/") and (ROOT / f).is_file()]
    shas = []
    for w in WEIGHTS:
        shas.append(f"{hashlib.sha256((ROOT / w).read_bytes()).hexdigest()}  {w}")
    with tarfile.open(path, "w:gz") as t:
        for f in files + WEIGHTS:
            t.add(ROOT / f, arcname=f"skyfetch/{f}")
        for f in PROBE_FILES:
            t.add(ROOT / PROBE_DIR / f, arcname=f"up/probe/{f}")
    (path.parent / "weights.sha256").write_text("\n".join(shas) + "\n")
    return path


class Box:
    def __init__(self, ident, key, log):
        self.id, self.key, self.log = ident, key, log
        self.who = self.port = None

    def say(self, m):
        line = f"{time.strftime('%H:%M:%S')} {m}"
        print(line, flush=True)
        with open(self.log, "a") as f:
            f.write(line + "\n")

    def addr(self):
        st = vast("show", "instance", self.id)
        out = []
        try:
            out.append(("root@" + st["public_ipaddr"].strip(), str(int(st["ports"]["22/tcp"][0]["HostPort"]))))
        except (KeyError, TypeError, IndexError, ValueError, AttributeError):
            pass
        if st.get("ssh_host") and st.get("ssh_port"):
            out.append(("root@" + st["ssh_host"], str(st["ssh_port"])))
        return out

    def login(self, deadline):
        while time.time() < deadline:
            for who, port in self.addr():
                r = subprocess.run(["ssh", *SSH, "-i", str(self.key), "-p", port, who, "true"], capture_output=True, timeout=40)
                if r.returncode == 0:
                    self.who, self.port = who, port
                    return
            time.sleep(15)
        raise Stop("no SSH login within the start time")

    def ssh(self, cmd, timeout=600):
        return subprocess.run(["ssh", *SSH, "-i", str(self.key), "-p", self.port, self.who, cmd],
                              capture_output=True, text=True, timeout=timeout)

    def scp_up(self, src, dst):
        subprocess.run(["scp", *SSH, "-i", str(self.key), "-P", self.port, *map(str, src), f"{self.who}:{dst}"], check=True, timeout=3600)

    def rsync_down(self, src, dst):
        subprocess.run(["rsync", "-a", "-e", f"ssh {' '.join(SSH)} -i {self.key} -p {self.port}", f"{self.who}:{src}", str(dst)],
                       timeout=3600)

    def job(self, cmd, name, limit_s, poll=30):
        """Run cmd detached on the box, wait for /workspace/out/<name>.exit (or the time limit)."""
        self.ssh(f"mkdir -p /workspace/out; nohup bash -c '{cmd}; echo $? > /workspace/out/{name}.exit' > /workspace/out/{name}.stdout 2>&1 &")
        t0 = time.time()
        while time.time() - t0 < limit_s:
            time.sleep(poll)
            try:
                r = self.ssh(f"cat /workspace/out/{name}.exit 2>/dev/null; tail -2 /workspace/out/{name}.stdout", timeout=60)
            except subprocess.TimeoutExpired:
                continue
            lines = r.stdout.strip().splitlines()
            if lines and lines[0].strip().lstrip("-").isdigit():
                return int(lines[0])
        raise Stop(f"{name}: no end within {limit_s} s")


def run(a):
    if not 0 < a.max_usd <= HARD_MAX_USD:
        raise Stop(f"--max-usd must be in (0, {HARD_MAX_USD}]")
    if a.machine:                          # user 2027-01-01: SubVLA's Gazebo machines first, exactly that machine
        live = sorted(vast("search", "offers", f"machine_id={a.machine} rentable=true num_gpus=1", "--storage", DISK,
                           "-o", "dph"), key=lambda o: o["dph_total"])
        o = live[0] if live else None
        a.offer = o["id"] if o else a.offer
    else:
        live = offers()
        o = pick(live, a.offer)
    if o is None:
        raise Stop(f"offer {a.offer} / machine {a.machine} not available (run `box.py offers` again)")
    if o["id"] != a.offer:
        print(f"faster-per-core box listed (user rule): taking {describe(o)} instead of {a.offer}")
    mins = minutes_for(o["dph_total"], a.max_usd)
    out = ROOT / f"results/demo_film/box_{time.strftime('%Y%m%dT%H%M%S')}"
    (out / "up").mkdir(parents=True)
    key = out / "key"
    subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-C", "skyfetch-film", "-f", str(key)], check=True)
    tgz = upload_tar(out / "up/skyfetch.tgz")
    c0 = credit()
    info = {"offer": describe(o), "dph": o["dph_total"], "self_destroy_min": mins, "credit_start": c0, "max_usd": a.max_usd}
    (out / "info.json").write_text(json.dumps(info, indent=1))
    box, ident, stop, quit_sync = None, None, threading.Event(), threading.Event()
    sync_lock = threading.Lock()
    destroyed = threading.Event()

    def guard():                                       # limit (2): credit read once a minute, until the box is gone
        while not stop.wait(60):
            try:
                spent = c0 - credit()
            except Exception:
                continue
            if spent >= a.max_usd - MARGIN_USD and ident and not destroyed.is_set():
                box.say(f"SPEND GUARD: ${spent:.3f} spent, destroying (limit ${a.max_usd:.2f})")
                destroy(ident)
                destroyed.set()
                return

    def sync_once():
        """Results + frames home (user 2027-01-01: every minute)."""
        with sync_lock:
            box.rsync_down("/workspace/out/", out / "box_out")
            box.rsync_down("/workspace/skyfetch/results/", out / "box_results")

    def syncer():
        while not quit_sync.wait(60):
            try:
                sync_once()
            except Exception as e:                      # noqa: BLE001 - the VPN may drop; the next minute retries
                box.say(f"sync failed ({e!r}); retry in 1 min")

    try:
        made = vast("create", "instance", o["id"], "--image", IMAGE, "--disk", DISK, "--label", "skyfetch-film",
                    "--env", "-p 22:22", "--cancel-unavail", "--entrypoint", "bash", "--args", "-c",
                    start_command(mins, (key.with_suffix(".pub")).read_text().strip()))
        ident = made["new_contract"]
        t_rent = time.time()
        box = Box(ident, key, out / "box.log")
        box.say(f"rented box {ident}: {describe(o)}; self-destroy after {mins} min; credit ${c0:.3f}")
        threading.Thread(target=guard, daemon=True).start()
        box.login(time.time() + 900)
        box.say("logged in; uploading")
        box.ssh("mkdir -p /workspace/up /workspace/out /workspace/skyfetch/results")
        box.scp_up([tgz, out / "up/weights.sha256"], "/workspace/up/")
        box.ssh("cd /workspace && tar -xzf up/skyfetch.tgz && mkdir -p skyfetch/results")
        threading.Thread(target=syncer, daemon=True).start()
        box.say("setup (apt + PX4 build)")
        rc = box.job("bash /workspace/skyfetch/tools/demo_film/box_setup.sh", "setup", 3600)
        if rc:
            raise Stop(f"setup failed rc={rc} (box_out/setup.stdout)")
        box.say(f"setup done; spent so far ${c0 - credit():.3f}; smoke test")
        rc = box.job("bash /workspace/skyfetch/tools/demo_film/box_run.sh smoke", "smoke", 1500)
        if rc:
            raise Stop(f"smoke test failed rc={rc} (box_out/smoke.log): no film run")
        pj = json.loads(box.ssh("cat /workspace/out/projection.json", timeout=60).stdout or "{}")
        fits, why = projection_fits(pj, time.time() - t_rent, mins)
        box.say(f"early check: {why}")
        if not fits:
            raise Stop("early check: setup + two film tries do not fit in the self-destroy time: stopping (user rule)")
        box.say(f"smoke PASS; spent ${c0 - credit():.3f}; film run")
        rc = box.job("bash /workspace/skyfetch/tools/demo_film/box_run.sh film", "film", 6000, poll=60)
        box.say(f"film rc={rc}")
    except Stop as e:
        (box.say if box else print)(f"STOP: {e}")
    finally:
        quit_sync.set()
        if ident and box and box.who:
            # user 2027-01-01: delete the box only once everything is home AND checked (the limit still wins)
            while not destroyed.is_set():
                try:
                    sync_once()
                    ok, why = verify(box, out)
                except Exception as e:                  # noqa: BLE001
                    ok, why = False, repr(e)
                box.say(f"home check: {'OK' if ok else 'NOT OK'} {why}")
                if ok:
                    break
                time.sleep(120)
        stop.set()
        if ident and not destroyed.is_set():
            destroy(ident)
            destroyed.set()
        if ident:
            (box.say if box else print)(f"box {ident} destroyed; reading the final credit in 2 min")
            time.sleep(120)
            try:
                info["credit_end"] = credit()
                info["real_cost_usd"] = round(c0 - info["credit_end"], 3)
            except Exception as e:                  # noqa: BLE001
                info["credit_end_error"] = repr(e)
            (out / "info.json").write_text(json.dumps(info, indent=1))
            print(json.dumps(info))
        key.unlink(missing_ok=True)


def listing(lines: str) -> dict:
    """'<size> <sha-or-> <relative path>' lines -> {path: (size, sha)}."""
    d = {}
    for ln in lines.splitlines():
        parts = ln.split(" ", 2)
        if len(parts) == 3:
            d[parts[2]] = (int(parts[0]), parts[1])
    return d


LIST_CMD = ("cd {root} && find out results -type f 2>/dev/null | sort | while read -r f; do "
            "s=$(stat -c %s \"$f\"); case \"$f\" in out/film/*) h=$(sha256sum \"$f\" | cut -c1-64);; *) h=-;; esac; "
            "echo \"$s $h $f\"; done")


def verify(box, out: Path):
    """Every file on the box (out/ + results/) is home with the same size; the film outputs also by sha256."""
    r = box.ssh("mkdir -p /tmp/v && ln -sfn /workspace/out /tmp/v/out && ln -sfn /workspace/skyfetch/results /tmp/v/results && "
                + LIST_CMD.format(root="/tmp/v") .replace("find out results", "find -L out results"), timeout=600)
    if r.returncode:
        return False, f"listing on the box failed: {r.stderr[-200:]}"
    remote = listing(r.stdout)
    loc = out / "_v"
    loc.mkdir(exist_ok=True)
    for n, tgt in (("out", out / "box_out"), ("results", out / "box_results")):
        (loc / n).unlink(missing_ok=True)
        (loc / n).symlink_to(tgt)
    lr = subprocess.run(["bash", "-c", LIST_CMD.format(root=str(loc)).replace("find out results", "find -L out results")],
                        capture_output=True, text=True, timeout=600)
    local = listing(lr.stdout)
    missing = [p for p in remote if p not in local]
    differ = [p for p in remote if p in local and local[p] != remote[p]]
    if not remote:
        return False, "nothing listed on the box"
    if missing or differ:
        return False, f"{len(missing)} missing, {len(differ)} different (e.g. {(missing + differ)[:3]})"
    return True, f"{len(remote)} files home, sizes equal, {sum(1 for v in remote.values() if v[1] != '-')} film files by sha256"


def destroy(ident):
    for _ in range(5):
        try:
            vast("destroy", "instance", ident, "-y", raw=False)
            return
        except Stop:
            time.sleep(10)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("offers")
    r = sub.add_parser("run")
    r.add_argument("--offer", type=int, default=0)
    r.add_argument("--machine", type=int, default=0)
    r.add_argument("--max-usd", type=float, default=HARD_MAX_USD)
    a = ap.parse_args()
    try:
        if a.cmd == "offers":
            print(f"credit ${credit():.3f}")
            for o in offers()[:6]:
                print(describe(o), f"-> self-destroy after {minutes_for(o['dph_total'], HARD_MAX_USD)} min")
        else:
            run(a)
    except Stop as e:
        sys.exit(f"STOP: {e}")


if __name__ == "__main__":
    main()
