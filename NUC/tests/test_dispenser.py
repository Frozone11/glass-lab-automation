"""Dispenser client against a fake dual-channel ESP32 (same replies as the firmware):  python -m pytest"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import pytest

import config
import dispenser


@pytest.fixture
def esp32(monkeypatch):
    state = {"opened": {1: 0.0, 2: 0.0}, "pulses": {1: 0, 2: 0}, "rejected": 0}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code, body, ctype="text/plain"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.end_headers()
            self.wfile.write(body.encode())

        def do_GET(self):
            u = urlparse(self.path)
            if parse_qs(u.query).get("key") != ["dispenser_control"]:
                return self.reply(401, "Unauthorized")
            if u.path in ("/pulse1", "/pulse2"):
                ch = int(u.path[-1])
                if time.time() - state["opened"][ch] < 0.2:
                    state["rejected"] += 1
                    return self.reply(409, f"Dispenser {ch} busy")
                state["opened"][ch] = time.time()
                state["pulses"][ch] += 1
                return self.reply(200, f"Dispenser {ch} pulse started")
            if u.path == "/api/status":
                return self.reply(200, json.dumps({"servo1": "closed", "pulses1": state["pulses"][1],
                                                   "servo2": "closed", "pulses2": state["pulses"][2]}),
                                  "application/json")
            self.reply(404, "Endpoint not found")

    srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    monkeypatch.setattr(config, "DISPENSER_HOST", f"127.0.0.1:{srv.server_address[1]}")
    yield state
    srv.shutdown()


def test_pulses_go_to_the_right_channel_without_409(esp32):
    dispenser.pulse(2, 3, log=lambda line: None)
    assert esp32["pulses"] == {1: 0, 2: 3} and esp32["rejected"] == 0
    assert dispenser.status()["pulses2"] == 3


def test_busy_channel_is_an_error_not_a_silent_underdose(esp32, monkeypatch):
    monkeypatch.setattr(config, "PULSE_GAP", 0)
    with pytest.raises(RuntimeError, match="HTTP 409 Dispenser 1 busy"):
        dispenser.pulse(1, 2, log=lambda line: None)


def test_wrong_key_and_stop(esp32, monkeypatch):
    monkeypatch.setattr(config, "DISPENSER_KEY", "nope")
    with pytest.raises(RuntimeError, match="HTTP 401"):
        dispenser.pulse(1, 1, log=lambda line: None)
    with pytest.raises(RuntimeError, match="after 0 of 5"):
        dispenser.pulse(1, 5, log=lambda line: None, stopped=lambda: True)
