"""Operator HMI for the Automated Sorting System (sorting firmware).

One process, Python standard library only:

- serves the operator page (index.html, app.js, style.css),
- receives the reports the controller pushes (2.1 status, 2.2 alarm,
  2.3 sorting result) on the same paths as the controller's SCADA receiver
  settings (--status-path, --alarm-path, --result-path). They are the only source of the machine status, the
  alarms and the results: the controller has no endpoint to read them,
- polls the controller (arm position, obstacle distance) to show whether it is
  online,
- sends the operator's commands to the controller (permit, start, conveyor
  jog, position config download). Only these /controller/... calls are made;
  arm and joint jogs stay on the commissioning panels,
- keeps everything on disk under data/: the last status and active alarms
  (state.json), every sorting result (results.csv), the event log
  (events.log) and the position config (position_config.json).

    python operator_hmi.py --esp32 http://192.168.1.50
    python operator_hmi.py --demo          simulated controller, no board needed

Set the controller's SCADA receiver to this PC and --port (serial panel,
Communication card). The report paths there and here must be the same; the
defaults here are the ones the controller uses:
/system/webdev/SortingDemo/report_status, /system/webdev/SortingDemo/report_alarm
and /scada/report-sorting-result. Do not run
the gateway or the HTTP test panel on the same port at the same time.
"""
from __future__ import annotations

import argparse
import collections
import csv
import io
import json
import os
import random
import re
import socket
import sys
import threading
import time
import urllib.error
import urllib.request
import webbrowser
from datetime import datetime
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

DEFAULT_PORT = 8080
DEFAULT_ESP32 = "http://192.168.1.50"
HERE = os.path.dirname(os.path.abspath(__file__))
MAX_BODY = 64 * 1024
MAX_EVENTS = 1000
MAX_RESULTS = 5000
POLL_INTERVAL_S = 1.0
READ_TIMEOUT_S = 2.0
MOTION_TIMEOUT_S = 40.0  # 470 mm of belt takes about 30 s
CONVEYOR_MAX_MM = 470

# Report paths: the same as the controller's SCADA receiver settings.
DEFAULT_STATUS_PATH = "/system/webdev/SortingDemo/report_status"
DEFAULT_ALARM_PATH = "/system/webdev/SortingDemo/report_alarm"
DEFAULT_RESULT_PATH = "/scada/report-sorting-result"
# Internal names of the three reports (Store.handle_report).
KIND_STATUS = "/scada/report-current-status"
KIND_ALARM = "/scada/report-alarm"
KIND_RESULT = "/scada/report-sorting-result"

RESULT_FIELDS = ["time", "part_id", "origin", "destination", "repository",
                 "reading_result", "sorting_result"]
REPO_NAME = re.compile(r"^Repo[1-9][0-9]*$")


class BadRequest(Exception):
    pass


def now() -> str:
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def _field(body: dict, name: str, kind: type):
    value = body.get(name)
    if not isinstance(value, kind) or (kind is str and isinstance(value, bool)):
        raise BadRequest(f"{name} ({'boolean' if kind is bool else 'string'}) required")
    return value


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def check_position_config(cfg) -> str | None:
    """Same rules as the firmware (PositionConfig.cpp). None when valid."""
    if not isinstance(cfg, dict):
        return "config must be an object"
    repos = cfg.get("repositories")
    if not isinstance(repos, dict) or not 1 <= len(repos) <= 16:
        return "repositories: 1 to 16 entries required"
    for name, p in repos.items():
        if not REPO_NAME.match(name):
            return f'repository "{name}" is not named Repo<N>'
        if not isinstance(p, dict) or not all(_num(p.get(k)) for k in "xyz"):
            return f"{name}: x, y, z (numbers) required"
    dests = cfg.get("destinations")
    if not isinstance(dests, dict) or len(dests) > 64:
        return "destinations: at most 64 entries"
    for dest, repo in dests.items():
        if not 1 <= len(dest) <= 40:
            return "destination names must be 1 to 40 characters"
        if repo not in repos:
            return f'destination "{dest}": "{repo}" is not a repository'
    dock = cfg.get("part_dock")
    if not isinstance(dock, dict) or not all(_num(dock.get(k)) for k in "xyz"):
        return "part_dock: x, y, z (numbers) required"
    return None


# --------------------------------------------------------------------------- state


class Store:
    """Everything the page shows. Persisted under data/."""

    def __init__(self, data_dir: str, esp32_url: str) -> None:
        self.lock = threading.Lock()
        self.dir = data_dir
        os.makedirs(self.dir, exist_ok=True)
        self.esp32_url = esp32_url.rstrip("/")
        self.report_paths = {"status": DEFAULT_STATUS_PATH, "alarm": DEFAULT_ALARM_PATH,
                             "result": DEFAULT_RESULT_PATH}
        self.status: str | None = None
        self.status_since: str | None = None
        self.alarms: dict[str, str] = {}
        self.shift_start = now()
        self.last_report: str | None = None
        self.results: collections.deque = collections.deque(maxlen=MAX_RESULTS)
        self.events: collections.deque = collections.deque(maxlen=MAX_EVENTS)
        self.seq = 0
        self.link = {"online": None, "since": None, "error": None, "rtt_ms": None,
                     "pose": None, "distance": None, "last_ok": None}
        self.busy: str | None = None  # operator command waiting for its answer
        self.config: dict | None = None
        self.config_sent: str | None = None
        self._load()

    # ---- persistence (caller holds the lock unless noted)

    def _path(self, name: str) -> str:
        return os.path.join(self.dir, name)

    def _load(self) -> None:
        try:
            with open(self._path("state.json"), encoding="utf-8") as f:
                s = json.load(f)
            self.status = s.get("status")
            self.status_since = s.get("status_since")
            self.alarms = dict(s.get("alarms") or {})
            self.shift_start = s.get("shift_start") or self.shift_start
            self.last_report = s.get("last_report")
            self.config_sent = s.get("config_sent")
            # Saved esp32 address wins over the default, not over --esp32.
            if s.get("esp32_url") and self.esp32_url == DEFAULT_ESP32:
                self.esp32_url = s["esp32_url"]
        except (OSError, ValueError):
            pass
        try:
            with open(self._path("results.csv"), encoding="utf-8", newline="") as f:
                for row in csv.DictReader(f):
                    row["sorting_result"] = row.get("sorting_result") == "true"
                    self.results.append(row)
        except OSError:
            pass
        try:
            with open(self._path("position_config.json"), encoding="utf-8") as f:
                self.config = json.load(f)
        except (OSError, ValueError):
            self.config = None
        try:
            with open(self._path("events.log"), encoding="utf-8") as f:
                for line in f.readlines()[-200:]:
                    parts = line.rstrip("\n").split("\t", 2)
                    if len(parts) == 3:
                        self.seq += 1
                        self.events.append({"seq": self.seq, "time": parts[0],
                                            "kind": parts[1], "text": parts[2]})
        except OSError:
            pass

    def _save_state(self) -> None:
        s = {"status": self.status, "status_since": self.status_since, "alarms": self.alarms,
             "shift_start": self.shift_start, "last_report": self.last_report,
             "config_sent": self.config_sent, "esp32_url": self.esp32_url}
        tmp = self._path("state.json.tmp")
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(s, f, indent=1)
        os.replace(tmp, self._path("state.json"))

    def event(self, kind: str, text: str) -> None:
        self.seq += 1
        e = {"seq": self.seq, "time": now(), "kind": kind, "text": text}
        self.events.append(e)
        try:
            with open(self._path("events.log"), "a", encoding="utf-8") as f:
                f.write(f"{e['time']}\t{kind}\t{text}\n")
        except OSError:
            pass
        print(f"[{e['time']}] {kind:9} {text}", flush=True)

    # ---- reports from the controller

    def handle_report(self, path: str, body: dict) -> None:
        with self.lock:
            if path == KIND_STATUS:
                status = _field(body, "status", str)
                if status != self.status:
                    self.status, self.status_since = status, now()
                    self.event("status", status)
            elif path == KIND_ALARM:
                message = _field(body, "alarm_message", str)
                active = _field(body, "alarm_status", bool)
                if active and message not in self.alarms:
                    self.alarms[message] = now()
                    self.event("alarm-on", message)
                elif not active and message in self.alarms:
                    del self.alarms[message]
                    self.event("alarm-off", message)
            elif path == KIND_RESULT:
                r = {k: _field(body, k, str) for k in RESULT_FIELDS[1:-1]}
                r["sorting_result"] = _field(body, "sorting_result", bool)
                r["time"] = now()
                self._add_result(r)
            else:
                raise KeyError(path)
            self.last_report = now()
            self._save_state()

    def _add_result(self, r: dict) -> None:
        self.results.append(r)
        path = self._path("results.csv")
        new = not os.path.exists(path)
        with open(path, "a", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, fieldnames=RESULT_FIELDS)
            if new:
                w.writeheader()
            w.writerow({**r, "sorting_result": "true" if r["sorting_result"] else "false"})
        ok = "sorted" if r["sorting_result"] else "NOT sorted"
        self.event("result", f"part {r['part_id']} -> {r['repository']} ({ok})")

    # ---- what the page polls

    def snapshot(self, since: int) -> dict:
        with self.lock:
            shift = [r for r in self.results if r["time"] >= self.shift_start]
            by_repo: dict[str, int] = {}
            for r in shift:
                if r["sorting_result"]:
                    by_repo[r["repository"]] = by_repo.get(r["repository"], 0) + 1
            return {
                "server_time": now(),
                "esp32_url": self.esp32_url,
                "report_paths": self.report_paths,
                "status": self.status,
                "status_since": self.status_since,
                "alarms": [{"message": m, "since": t} for m, t in self.alarms.items()],
                "last_report": self.last_report,
                "link": dict(self.link),
                "busy": self.busy,
                "shift": {
                    "start": self.shift_start,
                    "sorted": sum(1 for r in shift if r["sorting_result"]),
                    "failed": sum(1 for r in shift if not r["sorting_result"]),
                    "unreadable": sum(1 for r in shift if r["destination"] in ("none", "fault")),
                    "by_repo": by_repo,
                },
                "recent": list(self.results)[-30:][::-1],
                "config_sent": self.config_sent,
                "seq": self.seq,
                "events": [e for e in self.events if e["seq"] > since or since > self.seq],
            }


# --------------------------------------------------------------------------- controller


def post_json(url: str, body: dict, timeout: float) -> tuple[int, dict]:
    """POSTs JSON. Returns (HTTP status, answer). Raises OSError when unreachable."""
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            code, text = resp.status, resp.read().decode("utf-8", "replace")
    except urllib.error.HTTPError as e:
        code, text = e.code, e.read().decode("utf-8", "replace")
    except urllib.error.URLError as e:
        raise OSError(str(e.reason)) from None
    try:
        return code, (json.loads(text) if text.strip() else {})
    except ValueError:
        return code, {"error": "answer is not JSON"}


class Controller:
    """Talks to the real ESP32."""

    def __init__(self, store: Store) -> None:
        self.store = store

    def call(self, endpoint: str, body: dict, timeout: float) -> tuple[int, dict]:
        with self.store.lock:
            base = self.store.esp32_url
        return post_json(base + endpoint, body, timeout)


class SimController:
    """--demo: a controller that behaves like the sorting firmware, roughly."""

    STEPS = ["moving conveyor", "read label", "generate trajectory", "pick up", "place"]

    def __init__(self, store: Store) -> None:
        self.store = store
        self.lock = threading.Lock()
        self.permit = False
        self.auto = False
        self.pose = {"x": 150.0, "y": 0.0, "z": 120.0}
        self.config = store.config or {
            "repositories": {"Repo1": {"x": 120, "y": 150, "z": 20},
                             "Repo2": {"x": 200, "y": 120, "z": 20},
                             "Repo3": {"x": 220, "y": -60, "z": 20}},
            "destinations": {"Hamilton": "Repo1", "Toronto": "Repo2", "none": "Repo3"},
            "part_dock": {"x": 180, "y": -150, "z": 15},
        }
        self.part = 10230
        self._report(KIND_STATUS, {"status": "stop"})
        threading.Thread(target=self._run, daemon=True).start()

    def _report(self, path: str, body: dict) -> None:
        try:
            self.store.handle_report(path, body)
        except BadRequest:
            pass

    def _status(self, s: str) -> None:
        self._report(KIND_STATUS, {"status": s})

    def call(self, endpoint: str, body: dict, timeout: float) -> tuple[int, dict]:
        time.sleep(0.05)
        if endpoint == "/controller/get-current-arm-position":
            return 200, {k: round(v, 1) for k, v in self.pose.items()}
        if endpoint == "/controller/get-obstacle-distance":
            return 200, {"distance": random.randint(380, 420)}
        if endpoint == "/controller/set-running-permit":
            with self.lock:
                if body.get("permit") and not self.permit:
                    self.permit = True
                    for m in list(self.store.alarms):
                        self._report(KIND_ALARM,
                                     {"alarm_message": m, "alarm_status": False})
                    threading.Timer(1.5, self._recovered).start()
                elif not body.get("permit") and self.permit:
                    self.permit = self.auto = False
                    self._status("stop")
            return 200, {}
        if endpoint == "/controller/start":
            with self.lock:
                if body.get("start") and self.permit and not self.auto \
                        and self.store.status == "idle":
                    self.auto = True
            return 200, {}
        if endpoint == "/controller/move-conveyor":
            if self.store.status != "idle":
                return 200, {"operation_result": "rejected"}
            time.sleep(min(body.get("distance", 0) / 60, 8))
            return 200, {"operation_result": "success" if self.permit else "rejected"}
        if endpoint == "/controller/update-position-config":
            ok = self.store.status == "idle" and check_position_config(body) is None
            if ok:
                self.config = body
            return 200, {"operation_done": ok}
        return 404, {"error": "unknown endpoint"}

    def _recovered(self) -> None:
        with self.lock:
            if self.permit:
                self._status("idle")

    def _run(self) -> None:
        while True:
            time.sleep(0.2)
            if not self.auto:
                continue
            self.part += 1
            dests = [d for d in self.config["destinations"] if d != "none"] or ["none"]
            dest = random.choice(dests + ["none"] if random.random() < 0.1 else dests)
            repo = self.config["destinations"].get(dest) or "Repo1"
            for step in self.STEPS:
                if not self.auto:
                    break
                self._status(step)
                for _ in range(8):
                    time.sleep(0.2)
                    self.pose["x"] += random.uniform(-6, 6)
                    self.pose["y"] += random.uniform(-6, 6)
                    if not self.auto:
                        break
                if step == "read label" and random.random() < 0.04:
                    with self.lock:
                        self.auto = self.permit = False
                    self._report(KIND_ALARM,
                                 {"alarm_message": "Vision fault", "alarm_status": True})
                    self._report(KIND_RESULT, {
                        "reading_result": "fault", "origin": "fault", "destination": "fault",
                        "part_id": "fault", "repository": "manual", "sorting_result": False})
                    self._status("stop")
                    break
            else:
                self._report(KIND_RESULT, {
                    "reading_result": "success", "origin": "Montreal", "destination": dest,
                    "part_id": str(self.part), "repository": repo, "sorting_result": True})
                if random.random() < 0.08:  # belt empty: back to IDLE
                    with self.lock:
                        self.auto = False
                    self._status("idle")


# --------------------------------------------------------------------------- polling


def poll_forever(store: Store, ctl) -> None:
    while True:
        t0 = time.monotonic()
        err = None
        pose = dist = None
        try:
            code, pose = ctl.call("/controller/get-current-arm-position", {}, READ_TIMEOUT_S)
            if code != 200:
                err = f"HTTP {code}"
            else:
                code, d = ctl.call("/controller/get-obstacle-distance", {}, READ_TIMEOUT_S)
                dist = d.get("distance") if code == 200 else None
        except (OSError, socket.timeout, TimeoutError) as e:
            err = str(e) or type(e).__name__
        rtt = round((time.monotonic() - t0) * 1000)
        with store.lock:
            link = store.link
            online = err is None
            if online != link["online"]:
                link["online"], link["since"] = online, now()
                store.event("link", "controller online" if online
                            else f"controller offline ({err})")
            link["error"] = err
            if online:
                link.update(rtt_ms=rtt, pose=pose, distance=dist, last_ok=now())
        time.sleep(max(0.1, POLL_INTERVAL_S - (time.monotonic() - t0)))


# --------------------------------------------------------------------------- HTTP


def make_handler(store: Store, ctl, verbose: bool, report_paths: dict[str, str]):
    """report_paths: path the controller POSTs to -> KIND_STATUS / KIND_ALARM / KIND_RESULT."""
    def run_command(action: str, body: dict) -> dict:
        """One operator command. Returns {"ok", "message", "answer"}."""
        if action == "permit_on":
            ep, req, timeout, label = "/controller/set-running-permit", {"permit": True}, 5, "Reset / run permit ON"
        elif action == "permit_off":
            ep, req, timeout, label = "/controller/set-running-permit", {"permit": False}, 5, "STOP (run permit OFF)"
        elif action == "start":
            ep, req, timeout, label = "/controller/start", {"start": True}, 5, "Start AUTO"
        elif action == "conveyor":
            mm = body.get("distance")
            fwd = body.get("forward")
            if not isinstance(mm, int) or isinstance(mm, bool) or not 1 <= mm <= CONVEYOR_MAX_MM \
                    or not isinstance(fwd, bool):
                raise BadRequest(f"distance 1 to {CONVEYOR_MAX_MM} mm and forward required")
            ep, req, timeout = "/controller/move-conveyor", {"direction": fwd, "distance": mm}, MOTION_TIMEOUT_S
            label = f"Conveyor {'forward' if fwd else 'backward'} {mm} mm"
        elif action == "download_config":
            with store.lock:
                cfg = store.config
            if cfg is None:
                raise BadRequest("no position config saved yet")
            ep, req, timeout, label = "/controller/update-position-config", cfg, 10, "Download position config"
        else:
            raise BadRequest("unknown action")

        stop = action == "permit_off"
        with store.lock:
            if store.busy and not stop:
                return {"ok": False, "message": f"busy: {store.busy}"}
            if not stop:
                store.busy = label
            store.event("operator", label)
        try:
            code, ans = ctl.call(ep, req, timeout)
        except (OSError, socket.timeout, TimeoutError) as e:
            code, ans = 0, {"error": str(e) or "no answer"}
        finally:
            if not stop:
                with store.lock:
                    store.busy = None

        if code != 200:
            msg = ans.get("error") or f"HTTP {code}"
            ok = False
        elif "operation_result" in ans:
            ok = ans["operation_result"] == "success"
            msg = ans["operation_result"]
        elif "operation_done" in ans:
            ok = ans["operation_done"] is True
            msg = "accepted" if ok else "refused by the controller (only in IDLE, or config invalid)"
        else:
            ok, msg = True, "sent"
        with store.lock:
            if action == "download_config" and ok:
                store.config_sent = now()
                store._save_state()
            if not ok:
                store.event("refused", f"{label}: {msg}")
        return {"ok": ok, "message": msg, "answer": ans}

    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=HERE, **kwargs)

        def log_message(self, format, *args):
            if verbose:
                super().log_message(format, *args)

        def end_headers(self):
            self.send_header("Cache-Control", "no-store")
            super().end_headers()

        def send_body(self, code: int, data: bytes, ctype: str, extra=None) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)

        def send_json(self, code: int, obj) -> None:
            self.send_body(code, json.dumps(obj).encode(), "application/json")

        def read_json(self):
            length = int(self.headers.get("Content-Length") or 0)
            if length > MAX_BODY:
                raise BadRequest("body too large")
            raw = self.rfile.read(length) if length else b""
            try:
                body = json.loads(raw.decode("utf-8")) if raw.strip() else {}
            except ValueError:
                raise BadRequest("malformed JSON") from None
            if not isinstance(body, dict):
                raise BadRequest("body must be a JSON object")
            return body

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/api/state":
                try:
                    since = int(parse_qs(url.query).get("since", ["0"])[0])
                except ValueError:
                    since = 0
                self.send_json(200, store.snapshot(since))
            elif url.path == "/api/config":
                with store.lock:
                    self.send_json(200, {"config": store.config, "sent": store.config_sent})
            elif url.path == "/api/results":
                with store.lock:
                    rows = list(store.results)[-500:][::-1]
                self.send_json(200, {"results": rows})
            elif url.path == "/api/results.csv":
                with store.lock:
                    rows = list(store.results)
                buf = io.StringIO()
                w = csv.DictWriter(buf, fieldnames=RESULT_FIELDS)
                w.writeheader()
                for r in rows:
                    w.writerow({**r, "sorting_result": "true" if r["sorting_result"] else "false"})
                name = f"sorting_results_{datetime.now():%Y%m%d_%H%M}.csv"
                self.send_body(200, buf.getvalue().encode("utf-8-sig"), "text/csv; charset=utf-8",
                               {"Content-Disposition": f'attachment; filename="{name}"'})
            elif url.path in ("/", "", "/index.html", "/app.js", "/style.css"):
                self.path = url.path if url.path.endswith((".html", ".js", ".css")) else "/index.html"
                super().do_GET()
            else:
                # Only the page itself: never the data folder or the script.
                self.send_json(404, {"error": "not found"})

        def do_POST(self):
            path = urlparse(self.path).path
            try:
                if path in report_paths:
                    body = self.read_json()
                    store.handle_report(report_paths[path], body)
                    self.send_json(200, {})
                elif path == "/api/command":
                    body = self.read_json()
                    self.send_json(200, run_command(str(body.get("action")), body))
                elif path == "/api/config":
                    body = self.read_json()
                    cfg = body.get("config")
                    err = check_position_config(cfg)
                    if err:
                        raise BadRequest(err)
                    with store.lock:
                        store.config = cfg
                        with open(store._path("position_config.json"), "w", encoding="utf-8") as f:
                            json.dump(cfg, f, indent=1)
                        store.event("operator", "position config saved on the HMI")
                    self.send_json(200, {"ok": True})
                elif path == "/api/shift/reset":
                    with store.lock:
                        store.shift_start = now()
                        store._save_state()
                        store.event("operator", "new shift: counters reset")
                    self.send_json(200, {"ok": True})
                elif path == "/api/settings":
                    body = self.read_json()
                    url = body.get("esp32_url")
                    if not isinstance(url, str) or not re.match(r"^https?://[^\s/]+$", url.strip().rstrip("/")):
                        raise BadRequest("address must look like http://192.168.1.50")
                    with store.lock:
                        store.esp32_url = url.strip().rstrip("/")
                        store._save_state()
                        store.event("operator", f"controller address set to {store.esp32_url}")
                    self.send_json(200, {"ok": True})
                else:
                    self.send_json(404, {"error": "unknown endpoint"})
            except BadRequest as e:
                if path in report_paths:
                    print(f"[{now()}] {path} rejected: {e}", flush=True)
                self.send_json(400, {"error": str(e)})

    return Handler


def local_ips() -> list[str]:
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--esp32", default=DEFAULT_ESP32, help=f"controller base URL (default {DEFAULT_ESP32})")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"port of the page and the reports (default {DEFAULT_PORT})")
    ap.add_argument("--status-path", default=DEFAULT_STATUS_PATH, help=f"path of the status report (default {DEFAULT_STATUS_PATH})")
    ap.add_argument("--alarm-path", default=DEFAULT_ALARM_PATH, help=f"path of the alarm report (default {DEFAULT_ALARM_PATH})")
    ap.add_argument("--result-path", default=DEFAULT_RESULT_PATH, help=f"path of the sorting result report (default {DEFAULT_RESULT_PATH})")
    ap.add_argument("--host", default="0.0.0.0", help="listen address (default 0.0.0.0)")
    ap.add_argument("--data", default=os.path.join(HERE, "data"), help="data folder (default data/ next to this script)")
    ap.add_argument("--demo", action="store_true", help="simulated controller, no board needed (data in data_demo/)")
    ap.add_argument("--no-browser", action="store_true", help="do not open the browser")
    ap.add_argument("--verbose", action="store_true", help="log every HTTP request")
    args = ap.parse_args()
    paths = {"status": args.status_path, "alarm": args.alarm_path, "result": args.result_path}
    for name, path in paths.items():
        if not path.startswith("/") or " " in path or path.startswith(("/api/", "/index.html", "/app.js", "/style.css")):
            ap.error(f"--{name}-path must start with / and not clash with the page: {path}")
    if len(set(paths.values())) != 3:
        ap.error("the three report paths must be different")
    report_paths = {paths["status"]: KIND_STATUS, paths["alarm"]: KIND_ALARM, paths["result"]: KIND_RESULT}

    data_dir = os.path.join(HERE, "data_demo") if args.demo and args.data == os.path.join(HERE, "data") else args.data
    store = Store(data_dir, "demo://simulated" if args.demo else args.esp32)
    store.report_paths = paths
    ctl = SimController(store) if args.demo else Controller(store)

    try:
        httpd = ThreadingHTTPServer((args.host, args.port), make_handler(store, ctl, args.verbose, report_paths))
    except OSError as e:
        print(f"[!] Cannot listen on {args.host}:{args.port}: {e}")
        print("    Is the gateway or another panel already running on this port? Try --port 8082.")
        sys.exit(1)
    httpd.daemon_threads = True
    with store.lock:
        store.event("system", "HMI server started" + (" (demo)" if args.demo else ""))
    threading.Thread(target=poll_forever, args=(store, ctl), daemon=True).start()

    url = f"http://localhost:{args.port}/"
    print("=" * 64)
    print(" Sorting System - Operator HMI" + ("  [DEMO]" if args.demo else ""))
    print("=" * 64)
    print(f"[*] Page:        {url}")
    print(f"[*] Controller:  {store.esp32_url}")
    print(f"[*] Data folder: {data_dir}")
    if not args.demo:
        print(f"[*] Reports:     the controller's SCADA receiver must be this PC, port {args.port}")
        for ip in local_ips():
            print(f"      host {ip}, port {args.port}")
        print(f"      status path {paths['status']}")
        print(f"      alarm path  {paths['alarm']}")
        print(f"      result path {paths['result']}")
        print(" Allow the port through the Windows firewall so the controller can reach it.")
    print(" Ctrl + C stops the server.")
    print("=" * 64, flush=True)

    if not args.no_browser:
        threading.Timer(1.0, webbrowser.open, args=(url,)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n[*] Server stopped.")
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
