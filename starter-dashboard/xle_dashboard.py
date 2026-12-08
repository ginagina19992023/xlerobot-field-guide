#!/usr/bin/env python3
"""A minimal control dashboard for an XLeRobot, to start your own from.

    python xle_dashboard.py                      # 127.0.0.1:8770, prints a token
    python xle_dashboard.py --host 0.0.0.0       # reachable from your LAN / hotspot
    python xle_dashboard.py --commands my.json   # your own command list

What it does, and nothing more:

* GET  /                  the page (index.html next to this file)
* GET  /api/status        serial ports and cameras (present? held by which process?), disk,
                          memory, temperature, running jobs. Never opens a port or a camera.
* POST /api/run           {"key": "..."}: start one command from commands.json. Nothing else
                          can be run. A command marked "bus": true is refused while another
                          bus job runs or while any other process holds a serial port.
* POST /api/stop          {"id": "..."}: stop one job (SIGTERM, then SIGKILL).
* POST /api/estop         stop every job, then run the "estop" command if one is configured.
* GET  /api/log?id=...    last lines of a job's output.

Every /api call needs the token (header X-Auth-Token or ?token=). Plain HTTP: keep it on the
robot's hotspot, your LAN or a VPN. Do not port-forward it or put a public tunnel in front of it.

Standard library only. See the guide, section 3, for what to add next.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import secrets
import shutil
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
LOG_DIR = Path("/tmp/xle_dashboard")
SERIAL_GLOBS = ("/dev/ttyACM*", "/dev/ttyUSB*")
CAMERA_GLOB = "/dev/v4l/by-path/*video-index0"

JOBS: dict[str, dict] = {}
JOBS_LOCK = threading.Lock()


# ----------------------------------------------------------------------------- status

def holders(path: str) -> list[int]:
    """PIDs that have `path` open, found through /proc. Reads only; never opens the device."""
    try:
        real = os.path.realpath(path)
    except OSError:
        return []
    pids = []
    for fd_dir in glob.glob("/proc/[0-9]*/fd"):
        try:
            for fd in os.listdir(fd_dir):
                try:
                    if os.readlink(f"{fd_dir}/{fd}") == real:
                        pids.append(int(fd_dir.split("/")[2]))
                        break
                except OSError:
                    continue
        except OSError:
            continue
    return pids


def proc_name(pid: int) -> str:
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()[:120]
    except OSError:
        return "?"


def devices(patterns) -> list[dict]:
    out = []
    for pat in patterns:
        for dev in sorted(glob.glob(pat)):
            out.append({"path": dev, "held_by": [{"pid": p, "cmd": proc_name(p)} for p in holders(dev)]})
    return out


def system() -> dict:
    total, used, free = shutil.disk_usage(Path.home())
    mem = {}
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            k, v = line.split(":", 1)
            mem[k] = int(v.split()[0])
    except OSError:
        pass
    temps = []
    for z in glob.glob("/sys/class/thermal/thermal_zone*/temp"):
        try:
            temps.append(int(Path(z).read_text()) / 1000)
        except (OSError, ValueError):
            pass
    return {
        "disk_free_gb": round(free / 1e9, 1),
        "mem_available_gb": round(mem.get("MemAvailable", 0) / 1e6, 2),
        "mem_total_gb": round(mem.get("MemTotal", 0) / 1e6, 2),
        "max_temp_c": max(temps) if temps else None,
    }


def job_view(j: dict) -> dict:
    return {k: j[k] for k in ("id", "key", "label", "pid", "started", "ended", "returncode", "bus")}


def status() -> dict:
    with JOBS_LOCK:
        for j in JOBS.values():
            if j["ended"] is None and j["proc"].poll() is not None:
                j["ended"], j["returncode"] = time.time(), j["proc"].returncode
        jobs = [job_view(j) for j in JOBS.values()]
    return {"serial": devices(SERIAL_GLOBS), "cameras": devices([CAMERA_GLOB]), "system": system(),
            "jobs": sorted(jobs, key=lambda j: j["started"], reverse=True)[:20]}


# ----------------------------------------------------------------------------- jobs

def load_commands(path: Path) -> dict:
    data = json.loads(path.read_text())
    for key, c in data.get("commands", {}).items():
        if not isinstance(c.get("argv"), list) or not all(isinstance(a, str) for a in c["argv"]):
            raise SystemExit(f"commands.json: {key}: argv must be a list of strings")
    return data


def start(cmds: dict, key: str) -> dict:
    c = cmds["commands"].get(key)
    if c is None:
        return {"error": f"unknown command {key!r}"}
    my_pids = set()
    with JOBS_LOCK:
        running = [j for j in JOBS.values() if j["ended"] is None and j["proc"].poll() is None]
        my_pids = {j["pid"] for j in running}
        if c.get("bus") and any(j["bus"] for j in running):
            return {"error": "another job is using the serial bus; stop it first"}
    if c.get("bus"):
        foreign = [d for d in devices(SERIAL_GLOBS) if any(h["pid"] not in my_pids for h in d["held_by"])]
        if foreign:
            return {"error": "a serial port is held by another program", "held": foreign}
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    jid = time.strftime("%H%M%S") + "-" + secrets.token_hex(2)
    log = LOG_DIR / f"{key}-{jid}.log"
    argv = [sys.executable if a == "{python}" else a for a in c["argv"]]
    fh = open(log, "wb")
    try:
        proc = subprocess.Popen(argv, cwd=str(REPO), stdout=fh, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
    except OSError as e:
        fh.close()
        return {"error": f"could not start {argv[0]}: {e.strerror or e}"}
    job = {"id": jid, "key": key, "label": c.get("label", key), "pid": proc.pid, "proc": proc, "log": log,
           "started": time.time(), "ended": None, "returncode": None, "bus": bool(c.get("bus"))}
    with JOBS_LOCK:
        JOBS[jid] = job
    return {"ok": True, "job": job_view(job)}


def terminate(job: dict, grace: float) -> None:
    if job["proc"].poll() is not None:
        return
    try:
        os.killpg(job["proc"].pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    deadline = time.time() + grace
    while time.time() < deadline and job["proc"].poll() is None:
        time.sleep(0.1)
    if job["proc"].poll() is None:
        try:
            os.killpg(job["proc"].pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def stop(jid: str) -> dict:
    job = JOBS.get(jid)
    if not job:
        return {"error": "no such job"}
    terminate(job, grace=8.0)
    return {"ok": True}


def estop(cmds: dict) -> dict:
    with JOBS_LOCK:
        jobs = list(JOBS.values())
    for j in jobs:
        terminate(j, grace=1.0)
    out = {"ok": True, "stopped": [j["id"] for j in jobs]}
    if "estop" in cmds:
        argv = [sys.executable if a == "{python}" else a for a in cmds["estop"]["argv"]]
        try:
            r = subprocess.run(argv, cwd=str(REPO), capture_output=True, text=True, timeout=20)
            out["estop_command"] = {"returncode": r.returncode, "output": (r.stdout + r.stderr)[-2000:]}
        except (OSError, subprocess.TimeoutExpired) as e:
            out["estop_command"] = {"returncode": -1, "output": f"e-stop command failed: {e}"}
    return out


# ----------------------------------------------------------------------------- http

class Handler(BaseHTTPRequestHandler):
    token = ""
    cmds: dict = {}

    def log_message(self, fmt, *args):
        pass

    def send(self, code: int, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def authed(self, q: dict) -> bool:
        given = self.headers.get("X-Auth-Token") or (q.get("token") or [""])[0]
        return bool(given) and secrets.compare_digest(given, self.token)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path in ("/", "/index.html"):
            return self.send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
        if not self.authed(q):
            return self.send(401, {"error": "token required"})
        if u.path == "/api/status":
            return self.send(200, status())
        if u.path == "/api/commands":
            return self.send(200, {"sections": self.cmds.get("sections", []),
                                   "commands": {k: {kk: v[kk] for kk in v if kk != "argv"} | {"argv": " ".join(v["argv"])}
                                                for k, v in self.cmds["commands"].items()},
                                   "has_estop_command": "estop" in self.cmds})
        if u.path == "/api/log":
            job = JOBS.get((q.get("id") or [""])[0])
            if not job:
                return self.send(404, {"error": "no such job"})
            lines = job["log"].read_text(errors="replace").splitlines()[-200:]
            return self.send(200, {"id": job["id"], "lines": lines})
        return self.send(404, {"error": "not found"})

    def do_POST(self):
        u = urlparse(self.path)
        if not self.authed(parse_qs(u.query)):
            return self.send(401, {"error": "token required"})
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
        except json.JSONDecodeError:
            return self.send(400, {"error": "bad json"})
        if u.path == "/api/run":
            r = start(self.cmds, str(body.get("key", "")))
            return self.send(400 if "error" in r else 200, r)
        if u.path == "/api/stop":
            return self.send(200, stop(str(body.get("id", ""))))
        if u.path == "/api/estop":
            return self.send(200, estop(self.cmds))
        return self.send(404, {"error": "not found"})


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--commands", type=Path, default=HERE / "commands.json")
    args = ap.parse_args()
    Handler.cmds = load_commands(args.commands)
    Handler.token = os.environ.get("XLE_TOKEN") or secrets.token_urlsafe(12)
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"\n  open http://{args.host}:{args.port}/   token: {Handler.token}")
    print("  plain HTTP: hotspot, LAN or VPN only. Ctrl-C to stop.\n")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for j in list(JOBS.values()):
            terminate(j, grace=2.0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
