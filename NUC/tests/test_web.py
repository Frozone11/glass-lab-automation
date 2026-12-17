"""Web server tests with a fake camera, no robot, MiR or oven:  python -m pytest"""
import json
import threading
import time
import urllib.error
import urllib.request

import cv2
import numpy as np
import pytest

import config
import main
import web
from ur5.vision import DICT


def wait_until(cond, timeout=3):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


class FakeWebCam:
    calib_error = "no camera.npz - run camera calibration first"

    def __init__(self):
        self.img = np.full((480, 640, 3), 255, np.uint8)
        self.img[140:340, 220:420] = cv2.cvtColor(cv2.aruco.generateImageMarker(DICT, 3, 200), cv2.COLOR_GRAY2BGR)

    def latest(self):
        return self.img.copy()

    def calibrate(self, wait, log):
        while wait("show the board") == "next":
            log("capture")


@pytest.fixture
def server(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "DATA", tmp_path)
    monkeypatch.setattr(main, "RECIPE_DIR", tmp_path / "recipes")
    monkeypatch.setattr(main, "LOG_DIR", tmp_path / "logs")
    monkeypatch.setattr(config, "MIR_IP", "127.0.0.1:1")      # STOP must not reach the real MiR ...
    monkeypatch.setattr(config, "OVENS", {o: {"host": "127.0.0.1:1", "key": "k"} for o in ("oven1", "oven2")})  # ... or ovens
    ctl = web.Controller(FakeWebCam(), web.Log())
    srv = web.make_server(ctl, port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{srv.server_address[1]}", ctl
    srv.shutdown()


def call(url, method="GET", data=None):
    req = urllib.request.Request(url, None if data is None else json.dumps(data).encode(), method=method)
    try:
        with urllib.request.urlopen(req, timeout=3) as r:
            body = r.read()
            return r.status, json.loads(body) if r.headers["Content-Type"] == "application/json" else body
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def state(url):
    return call(url + "/api/state")[1]


def test_page_and_state(server):
    url, _ = server
    code, body = call(url + "/")
    assert code == 200 and b"GlassLab MVP4" in body
    s = state(url)
    assert s["camera"] and s["tags_seen"] == [3]
    assert s["job"] is None and s["targets"] == [] and s["handeye"] is False


def test_stream_sends_jpeg_frames(server):
    url, _ = server
    with urllib.request.urlopen(url + "/stream", timeout=3) as r:
        head = r.read(300)
    assert head.startswith(b"--frame") and b"image/jpeg" in head


def test_bad_requests_rejected(server):
    url, _ = server
    assert call(url + "/api/setup", "POST", {"action": "teach", "name": "bad name!", "tag": 1})[0] == 400
    assert call(url + "/api/setup", "POST", {"action": "teach", "name": "oven1", "tag": 99})[0] == 400
    assert call(url + "/api/setup", "POST", {"action": "teach", "name": "s", "tag": None, "oven": "oven1"})[0] == 400
    assert call(url + "/api/setup", "POST", {"action": "teach", "name": "o", "tag": 1, "oven": "oven9"})[0] == 400
    assert call(url + "/api/command", "POST", {"line": "door oven9 open"})[0] == 400
    assert call(url + "/api/setup", "POST", {"action": "manual_handeye"})[0] == 400
    assert call(url + "/api/setup", "POST", {"action": "go", "name": "nowhere"})[0] == 400
    assert call(url + "/api/command", "POST", {"line": "pick nothere"})[0] == 400
    assert call(url + "/api/command", "POST", {"line": "home"})[0] == 400       # no home pose saved yet
    assert call(url + "/api/run", "POST", {"name": "nothere"})[0] == 400
    assert call(url + "/api/answer", "POST", {"key": "x"})[0] == 400
    assert call(url + "/api/answer", "POST", {"key": "next"})[0] == 409         # nothing waiting
    assert call(url + "/api/mir", "POST", {"pause": True})[0] == 502            # MiR not reachable: clear error
    assert call(url + "/api/bogus", "POST", {})[0] == 404
    assert call(url + "/api/logs/..%2Fsecret.log")[0] == 404


def test_calibration_prompts_through_http(server):
    url, ctl = server
    assert call(url + "/api/setup", "POST", {"action": "intrinsics"}) == (200, {"ok": True})
    assert wait_until(lambda: state(url)["job"]["state"] == "waiting")
    assert state(url)["job"]["prompt"] == "show the board"
    assert call(url + "/api/setup", "POST", {"action": "intrinsics"})[0] == 409  # one job at a time
    call(url + "/api/answer", "POST", {"key": "next"})
    assert wait_until(lambda: any("capture" in line for _, line in ctl.log.lines))
    assert wait_until(lambda: state(url)["job"]["state"] == "waiting")
    call(url + "/api/answer", "POST", {"key": "done"})
    assert wait_until(lambda: state(url)["job"]["state"] == "done")


def test_stop_ends_a_waiting_job(server):
    url, _ = server
    call(url + "/api/setup", "POST", {"action": "intrinsics"})
    assert wait_until(lambda: state(url)["job"]["state"] == "waiting")
    call(url + "/api/stop", "POST", {})
    assert wait_until(lambda: state(url)["job"]["state"] == "stopped")


def test_recipes_save_check_run_delete(server, monkeypatch):
    url, ctl = server
    pulses = []
    monkeypatch.setattr(web.mvp4.dispenser, "pulse", lambda ch, n, log, stopped: pulses.append((ch, n)))
    monkeypatch.setattr(config, "PULSE_GAP", 0)
    (config.DATA / "targets.json").write_text(json.dumps({"slot1": {"tag": None}, "slot2": {"tag": None}}))
    text = "crucible 1\n  dispense 2\ncrucible 2\n  dispense 3"
    assert call(url + "/api/recipes/first", "PUT", {"text": text, "create": True})[0] == 200
    assert call(url + "/api/recipes/first", "PUT", {"text": "x", "create": True})[0] == 409
    assert call(url + "/api/recipes/bad", "PUT", {"text": "crucible 1\nheat nowhere 1m 1200", "create": True})[0] == 200
    listed = {r["name"]: r for r in call(url + "/api/recipes")[1]}
    assert listed["first"]["steps"] == 4 and listed["bad"]["errors"][0]["message"] == "no taught target 'nowhere'"
    assert call(url + "/api/run", "POST", {"name": "bad"})[0] == 400               # problems: refused before moving
    assert call(url + "/api/validate", "POST", {"text": "crucible 2\ndispense 1"})[1] == {"steps": 2, "errors": []}
    assert call(url + "/api/run", "POST", {"name": "first"}) == (200, {"ok": True})
    assert wait_until(lambda: state(url)["job"]["state"] == "done")
    assert pulses == [(1, 2), (2, 3)]
    crucibles = {c["name"]: c for c in state(url)["crucibles"]}
    assert crucibles["1"]["mg"] == 2400 and crucibles["2"]["mg"] == 3600 and crucibles["2"]["slot"] == "slot2"
    assert call(url + "/api/recipes/first", "DELETE")[0] == 200
    assert [r["name"] for r in call(url + "/api/recipes")[1]] == ["bad"]


def test_mir_map_fetched_once(server, monkeypatch):
    url, ctl = server
    assert call(url + "/api/map")[0] == 503                                       # no MiR position yet
    fetched = []
    monkeypatch.setattr(web.MiR, "map", lambda self, guid: fetched.append(guid) or {"guid": guid, "png": "abc",
                                                                                    "resolution": 0.05})
    ctl.hw["mir"] = {"x": 3.2, "y": 1.5, "map_id": "g1"}
    assert call(url + "/api/map")[1]["guid"] == "g1"
    call(url + "/api/map")
    assert fetched == ["g1"]


def test_manual_crucible_commands(server, monkeypatch):
    url, ctl = server
    (config.DATA / "targets.json").write_text(json.dumps({"slot1": {"tag": None}, "oven1": {"tag": 1, "oven": "oven1"},
                                                         "plate1": {"tag": 3, "pour": True}}))
    assert call(url + "/api/command", "POST", {"line": "load 1 plate1"})[0] == 400  # a pour spot is not an oven
    assert call(url + "/api/command", "POST", {"line": "mark 1 oven1"}) == (200, {"ok": True})
    assert wait_until(lambda: not ctl.busy())
    assert {c["name"]: c for c in state(url)["crucibles"]}["1"]["where"] == "oven1"
    assert call(url + "/api/setup", "POST", {"action": "teach", "name": "p", "tag": 3, "pour": True,
                                             "oven": "oven1"})[0] == 400                  # pour spot with an oven

def test_delete_target_and_pose(server):
    url, _ = server
    (config.DATA / "targets.json").write_text(json.dumps({"slot1": {"tag": None}, "oven1": {"tag": 1, "oven": "oven1"}}))
    (config.DATA / "poses.json").write_text(json.dumps({"home": [0] * 6}))
    assert call(url + "/api/delete", "POST", {"kind": "targets", "name": "slot1"}) == (200, {"ok": True})
    assert call(url + "/api/delete", "POST", {"kind": "poses", "name": "home"}) == (200, {"ok": True})
    s = state(url)
    assert s["targets"] == [{"name": "oven1", "tag": 1, "oven": "oven1", "mission": None, "pour": False}] and s["poses"] == []   # old target keeps its oven
    assert s["ovens"] == ["oven1", "oven2"]
    assert call(url + "/api/delete", "POST", {"kind": "targets", "name": "slot1"})[0] == 404
    assert call(url + "/api/delete", "POST", {"kind": "../etc", "name": "x"})[0] == 400


def test_update_pulls_and_restarts_only_on_change(server, monkeypatch):
    url, ctl = server
    exits, replies = [], iter([(0, "Already up to date.\n"), (0, "Updating ab12..cd34\n web.py | 2 +-\n"),
                               (1, "fatal: unable to access github.com\n")])

    def fake_run(cmd, **kw):
        code, out = next(replies)
        return type("R", (), {"returncode": code, "stdout": out, "stderr": ""})()

    monkeypatch.setattr(web.subprocess, "run", fake_run)
    monkeypatch.setattr(web.threading, "Timer", lambda s, f, a: type("T", (), {"start": lambda self: exits.append(a)})())
    for expected_state, expected_exits in (("done", []), ("done", [[0]]), ("error", [[0]])):
        call(url + "/api/update", "POST", {})
        assert wait_until(lambda: not ctl.busy())
        assert state(url)["job"]["state"] == expected_state and exits == expected_exits


def test_set_station_mission_without_reteaching(server):
    url, _ = server
    (config.DATA / "targets.json").write_text(json.dumps({"oven1": {"tag": 1, "base_tag": [1]}, "slot1": {"tag": None}}))
    assert call(url + "/api/mission", "POST", {"name": "oven1", "mission": "go to oven1"}) == (200, {"ok": True})
    t = json.loads((config.DATA / "targets.json").read_text())["oven1"]
    assert t == {"tag": 1, "base_tag": [1], "mission": "go to oven1"}           # taught data untouched
    assert call(url + "/api/mission", "POST", {"name": "slot1", "mission": "x"})[0] == 400
    assert call(url + "/api/mission", "POST", {"name": "nope", "mission": "x"})[0] == 404
    assert call(url + "/api/mission", "POST", {"name": "oven1", "mission": ""}) == (200, {"ok": True})
    assert json.loads((config.DATA / "targets.json").read_text())["oven1"]["mission"] is None
