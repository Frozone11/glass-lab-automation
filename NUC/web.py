"""MVP4 web interface on the NUC:  python web.py   then open http://<NUC-IP>:8000

The developer page: run crucible recipes, edit them, watch the crucibles and the MiR on its map, control everything
by hand, calibrate and teach, read logs, update from git. (The lab-user and Morten pages will be trimmed views of
the same API.)
One job (a recipe, a manual command or a setup step) runs at a time in a worker thread. When a job needs the
operator it calls wait(msg): the page shows the message with Continue / Done and the job blocks until one is
pressed. STOP always works. Started on boot by glaslab.service; the Update button pulls from git and restarts.
"""
import json
import os
import queue
import re
import socket
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

import cv2
import numpy as np

import config
import dispenser
import main as mvp4
from mir import MiR
from oven import Oven
from ur5.arm import UR5, load, save
from ur5.vision import DICT, Camera

PAGE = Path(__file__).parent / "web" / "index.html"
NAME = re.compile(r"^[A-Za-z0-9_-]{1,30}$")
LOGFILE = re.compile(r"^[A-Za-z0-9_.-]+\.log$")


class ApiError(Exception):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


# ------------------------------- Log ---------------------------------

class Log:
    """Writes to the console and a log file, and keeps recent lines for the page."""

    def __init__(self, path=None):
        self.file = open(path, "a", encoding="utf-8") if path else None
        self.lines, self.seq, self.lock = deque(maxlen=2000), 0, threading.Lock()

    def __call__(self, msg):
        line = f"{time.strftime('%H:%M:%S')}  {msg}"
        print(line, flush=True)
        with self.lock:
            if self.file:
                self.file.write(f"{time.strftime('%Y-%m-%d')} {line}\n")
                self.file.flush()
            self.seq += 1
            self.lines.append((self.seq, line))

    def since(self, n):
        with self.lock:
            return [{"id": i, "text": t} for i, t in self.lines if i > n], self.seq


# ----------------------------- Hardware ------------------------------

def ur5_status(timeout=1):
    """Robot mode, safety mode and program state from the UR Dashboard Server (works next to RTDE)."""
    with socket.create_connection((config.ROBOT_IP, 29999), timeout=timeout) as sock:
        f = sock.makefile("rw", encoding="utf-8", newline="\n")
        f.readline()  # welcome banner

        def ask(cmd):
            f.write(cmd + "\n")
            f.flush()
            return re.sub(r"^[^:]*:\s*", "", f.readline().strip()).lower()
        return {"mode": ask("robotmode"), "safety": ask("safetymode")}


def poll_hardware(hw):
    """Keep hw (shown in the top bar) fresh in the background, so the page never waits on a device."""
    n = 0
    while True:
        for key, fn in (("mir", lambda: MiR().status(timeout=1)), ("ur5", ur5_status)):
            try:
                hw[key] = fn()
            except Exception as e:
                hw[key] = {"error": str(e)}
        ovens = {}
        for name in config.OVENS:
            try:
                oven = Oven(name)
                ovens[name] = {"door": oven.door(timeout=1), "temp": oven.temp(timeout=1)}
            except Exception as e:
                ovens[name] = {"error": str(e)}
        hw["ovens"] = ovens
        try:
            hw["dispensers"] = dispenser.status(timeout=1)
        except Exception as e:
            hw["dispensers"] = {"error": str(e)}
        if n % 15 == 0:  # mission list every ~30 s
            try:
                hw["missions"] = MiR().missions(timeout=2)
            except Exception:
                pass  # keep the last list: recipes are then still checked against it
        n += 1
        time.sleep(2)


# ---------------------------- Controller -----------------------------

class Controller:
    def __init__(self, cam, log):
        self.cam, self.log = cam, log
        self.lock = threading.Lock()
        self.job, self.thread, self.ur, self.runner = None, None, None, None
        self.abort = threading.Event()
        self.answers = queue.Queue()
        self.hw = {"mir": None, "ovens": {}, "ur5": None, "dispensers": None, "missions": []}
        self.plant = mvp4.Plant()
        self.maps = {}  # MiR map guid -> map (fetched once)

    # --- jobs ---
    def busy(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, job, target):
        with self.lock:
            if self.busy():
                raise ApiError(409, f"'{self.job['name']}' is still running - finish or stop it first")
            self.abort.clear()
            job.update(state="running", started=time.time(), ended=None, message="", prompt="")
            self.job = job
            self.thread = threading.Thread(target=self._run, args=(target,), daemon=True)
            self.thread.start()

    def _run(self, target):
        job = self.job
        self.log(f"== {job['name']}")
        try:
            target()
            job["state"] = "done"
            self.log(f"== {job['name']} finished")
        except Exception as e:
            stopped = self.abort.is_set() or isinstance(e, mvp4.Aborted)
            job.update(state="stopped" if stopped else "error", message="stopped by operator" if stopped else str(e))
            self.log(f"STOPPED: {job['name']}" if stopped else f"ERROR: {e}")
        finally:
            job.update(ended=time.time(), prompt="")
            if self.ur is not None:
                self.ur.close()
                self.ur = None

    def arm(self):
        """The UR5, connected on first use for the rest of the job."""
        if self.ur is None:
            self.ur = UR5.connect(self.cam, self.wait, self.log)
        return self.ur

    def wait(self, msg):
        """Called from the job thread: show msg, block until Continue ('next') or Done ('done')."""
        while not self.answers.empty():
            self.answers.get()  # ignore clicks from before this question
        self.job.update(state="waiting", prompt=msg)
        answer = self.answers.get()
        self.job.update(state="running", prompt="")
        if answer == "stop":
            raise mvp4.Aborted("stopped by operator")
        return answer

    def answer(self, key):
        if not self.job or self.job["state"] != "waiting":
            raise ApiError(409, "Nothing is waiting for Continue.")
        self.answers.put(key)

    def stop(self):
        self.abort.set()
        self.log("STOP pressed")
        self.answers.put("stop")
        if self.ur is not None:
            try:
                self.ur.c.stopScript()  # halts a running move; the move then fails and the job ends
            except Exception as e:
                self.log(f"   UR5: could not stop ({e})")
        stops = [("MiR", lambda: MiR().pause())] + [(o, lambda o=o: Oven(o).stop()) for o in config.OVENS]
        for name, fn in stops:
            try:
                fn()
            except Exception as e:
                self.log(f"   {name}: could not stop ({e})")

    def _runner(self):
        self.runner = mvp4.Runner(self.arm, MiR(), Oven, self.log, self.abort, self.wait, self.plant)
        return self.runner

    # --- what the page can start ---
    def run_recipe(self, name):
        if not NAME.match(name):
            raise ApiError(400, "Bad recipe name.")
        programs, steps = mvp4.load_recipe(name, self.hw["missions"])  # RecipeError -> 400 before anything moves
        job = {"kind": "recipe", "name": name, "step": 0, "total": len(steps),
               "steps": [{"line": n, "text": " ".join(t)} for n, t in steps]}
        self.start(job, lambda: self._runner().run(name, programs, steps, lambda i, n, line: job.update(step=i)))

    def command(self, line):
        tokens = mvp4.parse_line(line)
        if not tokens:
            raise ApiError(400, "Type a command, for example: gripper open")
        mvp4.check_step(tokens, self.hw["missions"])
        text = " ".join(tokens)
        self.start({"kind": "command", "name": text}, lambda: self._runner().execute(tokens))

    def setup(self, d):
        action, name = d.get("action"), str(d.get("name", ""))
        if action in ("save_pose", "teach") and not NAME.match(name):
            raise ApiError(400, "Name: 1-30 letters, digits, - or _")
        if action == "intrinsics":
            return self.start({"kind": "setup", "name": "camera calibration"},
                              lambda: self.cam.calibrate(self.wait, self.log))
        if action == "handeye":
            def handeye():
                s = self.arm().auto_handeye()
                self.log(f"tag position spread: mean {s.mean():.1f} mm, max {s.max():.1f} mm (want < 2-3 mm)")
            return self.start({"kind": "setup", "name": "hand-eye calibration"}, handeye)
        if action == "save_pose":
            def save_pose():
                self.arm().freedrive(f"Move the arm to the '{name}' pose.")
                self.arm().save_pose(name)
                self.log(f"pose '{name}' saved")
            return self.start({"kind": "setup", "name": f"save pose {name}"}, save_pose)
        if action == "search":
            return self.start({"kind": "setup", "name": "go to search pose"}, lambda: self.arm().search())
        if action == "go":
            if name not in load("poses"):
                raise ApiError(400, f"no pose '{name}'")
            return self.start({"kind": "setup", "name": f"go to {name}"}, lambda: self.arm().go(name))
        if action == "teach":
            tag = d.get("tag")
            if tag is not None and not (isinstance(tag, int) and 0 <= tag < 50):
                raise ApiError(400, "Tag: 0-49 (or none for a slot on the MiR)")
            oven = d.get("oven") or None
            if oven and tag is None:
                raise ApiError(400, "Door control needs a station with a tag, not a slot.")
            if oven and oven not in config.OVENS:
                raise ApiError(400, f"no oven '{oven}' in config.OVENS")

            pour = bool(d.get("pour"))
            if pour and (tag is None or oven):
                raise ApiError(400, "A pour spot is a station with a tag and no oven.")

            def teach():
                self.arm().teach(name, tag, oven, pour)
                self.log(f"target '{name}' saved")
            return self.start({"kind": "setup", "name": f"teach {name}"}, teach)
        raise ApiError(400, f"unknown setup action '{action}'")

    def set_mission(self, name, mission):
        """Set or change the MiR mission of a taught station - no re-teaching."""
        if self.busy():
            raise ApiError(409, "Something is running - finish or stop it first")
        targets = load("targets")
        if name not in targets:
            raise ApiError(404, f"no target '{name}'")
        if UR5.tag(targets[name]) is None:
            raise ApiError(400, "Slots ride on the MiR - only stations have a mission.")
        targets[name]["mission"] = mission or None
        save("targets", targets)
        self.log(f"{name}: MiR mission set to '{mission}'" if mission else f"{name}: MiR mission removed")

    def delete(self, kind, name):
        if kind not in ("targets", "poses"):
            raise ApiError(400, "kind must be targets or poses")
        if self.busy():
            raise ApiError(409, "Something is running - finish or stop it first")
        items = load(kind)
        if name not in items:
            raise ApiError(404, f"no {kind[:-1]} '{name}'")
        del items[name]
        save(kind, items)
        self.log(f"deleted {kind[:-1]} '{name}'")

    def update(self):
        """git pull; if anything changed, exit so systemd (Restart=always) starts the new code a few seconds later."""
        def pull():
            r = subprocess.run(["git", "pull"], cwd=Path(__file__).parent, capture_output=True, text=True, timeout=60)
            for line in (r.stdout + r.stderr).strip().splitlines():
                self.log("   " + line)
            if r.returncode != 0:
                raise RuntimeError("git pull failed - still running the old code")
            if "Already up to date" not in r.stdout:
                self.log("restarting with the new code in 2 s - the page reconnects by itself")
                threading.Timer(2, os._exit, [0]).start()
        self.start({"kind": "setup", "name": "update"}, pull)

    def state(self, since):
        lines, seq = self.log.since(since)
        job = dict(self.job) if self.job else None
        if job and self.runner and self.runner.wait_until and job["state"] == "running":
            job["wait_left"] = max(0, self.runner.wait_until - time.time())
        img = self.cam.latest()
        tags = tags_in(img)[1] if img is not None else []
        targets = load("targets")
        return {
            "job": job, "busy": self.busy(), "log": lines, "log_seq": seq, "hardware": self.hw,
            "camera": img is not None, "tags_seen": tags,
            "intrinsics": self.cam.calib_error or "ok",
            "handeye": (config.DATA / "handeye.npy").exists(),
            "poses": sorted(load("poses")),
            "targets": [{"name": k, "tag": UR5.tag(v), "oven": UR5.oven_of(v), "mission": v.get("mission"),
                         "pour": bool(v.get("pour"))} for k, v in sorted(targets.items())],
            "ovens": list(config.OVENS),
            "crucibles": [{"name": c, **cfg, **self.plant.crucibles[c]} for c, cfg in config.CRUCIBLES.items()],
            "mg_per_pulse": config.MG_PER_PULSE,
            "now": time.time(),
        }

    def mir_map(self):
        """The map the MiR is on right now (fetched from the MiR once per map)."""
        guid = (self.hw.get("mir") or {}).get("map_id")
        if not guid:
            raise ApiError(503, "MiR position not known (MiR not reachable?)")
        if guid not in self.maps:
            try:
                self.maps[guid] = MiR().map(guid)
            except RuntimeError as e:
                raise ApiError(502, str(e)) from None
        return self.maps[guid]


def tags_in(img, show_board=False):
    """Draw the detected tags (and the chessboard) on img -> (img, sorted tag ids)."""
    corners, ids, _ = cv2.aruco.ArucoDetector(DICT).detectMarkers(img)
    cv2.aruco.drawDetectedMarkers(img, corners, ids)
    if show_board:
        found, c = cv2.findChessboardCornersSB(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), config.BOARD)
        if found:
            cv2.drawChessboardCorners(img, config.BOARD, c, found)
    return img, [] if ids is None else sorted(int(i) for i in ids.ravel())


# ------------------------------ Recipes ------------------------------

def recipe_path(name):
    if not NAME.match(name or ""):
        raise ApiError(400, "Use letters, numbers, - and _ in recipe names (max 30).")
    return mvp4.RECIPE_DIR / f"{name}.txt"


def recipe_info(path, missions):
    _, steps, errors = mvp4.check_recipe_text(path.read_text(encoding="utf-8"), missions)
    return {"name": path.stem, "steps": len(steps), "modified": path.stat().st_mtime,
            "errors": [{"line": n, "message": m} for n, m in errors]}


def get_recipe(name, missions):
    path = recipe_path(name)
    if not path.is_file():
        raise ApiError(404, f"No recipe called {name}.")
    text = path.read_text(encoding="utf-8")
    _, steps, _ = mvp4.check_recipe_text(text, missions)
    return {**recipe_info(path, missions), "text": text,
            "step_list": [{"line": n, "text": " ".join(t)} for n, t in steps]}


def save_recipe(name, text, create, missions):
    path = recipe_path(name)
    if create and path.exists():
        raise ApiError(409, f"A recipe called {name} already exists.")
    mvp4.RECIPE_DIR.mkdir(parents=True, exist_ok=True)
    path.write_text(text.rstrip() + "\n", encoding="utf-8")
    return recipe_info(path, missions)


# ------------------------------- HTTP --------------------------------

def make_server(ctl, port=config.WEB_PORT):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, status, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def body(self):
            length = int(self.headers.get("Content-Length") or 0)
            try:
                return json.loads(self.rfile.read(length)) if length else {}
            except json.JSONDecodeError:
                raise ApiError(400, "Body must be JSON.") from None

        def handle_any(self, method):
            url = urlparse(self.path)
            parts = [unquote(p) for p in url.path.strip("/").split("/") if p]
            try:
                if method == "GET" and parts in ([], ["dev"]):
                    return self.send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                if method == "GET" and parts == ["stream"]:
                    return self.stream()
                if not parts or parts[0] != "api":
                    raise ApiError(404, "Not found.")
                self.send(200, self.api(method, parts[1:], parse_qs(url.query)))
            except ApiError as e:
                self.send(e.status, {"error": str(e)})
            except (mvp4.RecipeError, ValueError) as e:
                self.send(400, {"error": str(e)})
            except Exception as e:
                ctl.log(f"web error: {e!r}")
                self.send(500, {"error": f"Server error: {e}"})

        def api(self, method, p, query):
            route, missions = (method, p[0] if p else "", len(p)), ctl.hw["missions"]
            if route == ("GET", "map", 1):
                return ctl.mir_map()
            if route == ("GET", "help", 1):
                return {"recipe": mvp4.HELP, "manual": mvp4.MANUAL_HELP}
            if route == ("GET", "state", 1):
                return ctl.state(int(query.get("since", ["0"])[0]))
            if route == ("GET", "recipes", 1):
                mvp4.RECIPE_DIR.mkdir(parents=True, exist_ok=True)
                return [recipe_info(f, missions) for f in sorted(mvp4.RECIPE_DIR.glob("*.txt"),
                                                                 key=lambda f: f.stem.lower())]
            if route == ("GET", "recipes", 2):
                return get_recipe(p[1], missions)
            if route == ("PUT", "recipes", 2):
                d = self.body()
                return save_recipe(p[1], str(d.get("text", "")), bool(d.get("create")), missions)
            if route == ("DELETE", "recipes", 2):
                path = recipe_path(p[1])
                if not path.is_file():
                    raise ApiError(404, f"No recipe called {p[1]}.")
                path.unlink()
                return {"deleted": p[1]}
            if route == ("POST", "validate", 1):
                _, steps, errors = mvp4.check_recipe_text(str(self.body().get("text", "")), missions)
                return {"steps": len(steps), "errors": [{"line": n, "message": m} for n, m in errors]}
            if route == ("GET", "logs", 1):
                files = sorted(mvp4.LOG_DIR.glob("*.log"), key=lambda f: f.stat().st_mtime, reverse=True)
                return [{"name": f.name, "size": f.stat().st_size, "modified": f.stat().st_mtime} for f in files]
            if route == ("GET", "logs", 2):
                if not LOGFILE.match(p[1]) or not (mvp4.LOG_DIR / p[1]).is_file():
                    raise ApiError(404, "No such log file.")
                data = (mvp4.LOG_DIR / p[1]).read_bytes()
                return {"name": p[1], "truncated": len(data) > 300_000,
                        "text": data[-300_000:].decode("utf-8", errors="replace")}
            if method == "POST" and len(p) == 1:
                d = self.body()
                if p[0] == "run":
                    ctl.run_recipe(str(d.get("name", "")))
                elif p[0] == "command":
                    ctl.command(str(d.get("line", "")))
                elif p[0] == "setup":
                    ctl.setup(d)
                elif p[0] == "answer":
                    if d.get("key") not in ("next", "done"):
                        raise ApiError(400, "key must be next or done")
                    ctl.answer(d["key"])
                elif p[0] == "stop":
                    ctl.stop()
                elif p[0] == "mir":  # pause / continue: instant, also while a job runs
                    try:
                        MiR().pause() if d.get("pause") else MiR().resume()
                    except RuntimeError as e:
                        raise ApiError(502, str(e)) from None
                elif p[0] == "mission":
                    ctl.set_mission(str(d.get("name", "")), str(d.get("mission") or "").strip())
                elif p[0] == "delete":
                    ctl.delete(d.get("kind"), str(d.get("name", "")))
                elif p[0] == "update":
                    ctl.update()
                else:
                    raise ApiError(404, "Unknown API route.")
                return {"ok": True}
            raise ApiError(404, "Unknown API route.")

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while True:
                    img = ctl.cam.latest()
                    if img is None:
                        img = np.zeros((360, 640, 3), np.uint8)
                        cv2.putText(img, f"no image from camera {config.CAM}", (20, 180), 0, 0.8, (0, 0, 255), 2)
                    else:
                        job = ctl.job or {}
                        board = job.get("ended") is None and job.get("name") in ("camera calibration",
                                                                                 "hand-eye calibration")
                        img = tags_in(img, board)[0]
                    jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError):
                pass  # browser closed the page

        def do_GET(self):
            self.handle_any("GET")

        def do_POST(self):
            self.handle_any("POST")

        def do_PUT(self):
            self.handle_any("PUT")

        def do_DELETE(self):
            self.handle_any("DELETE")

    server = ThreadingHTTPServer(("", port), Handler)
    server.daemon_threads = True
    return server


if __name__ == "__main__":
    mvp4.LOG_DIR.mkdir(parents=True, exist_ok=True)
    log = Log(mvp4.LOG_DIR / f"web_{time.strftime('%Y%m%d_%H%M%S')}.log")
    ctl = Controller(Camera(), log)
    threading.Thread(target=poll_hardware, args=(ctl.hw,), daemon=True).start()
    srv = make_server(ctl)
    log(f"MVP4 developer page on http://localhost:{srv.server_address[1]}")
    srv.serve_forever()
