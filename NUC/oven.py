"""Oven door and temperature control through the oven's ESP32 (HTTP, same firmware and API as the MVP2 control script).
Ovens (address + API key) are set in config.OVENS."""
import re
import time
import urllib.error
import urllib.parse
import urllib.request

import config

# ESP32 firmware endpoints; all replies are plain text
ENDPOINTS = {
    "door_open": "/door/open",      # -> "opening" / "already open"
    "door_close": "/door/close",    # -> "closing" / "already closed"
    "door_status": "/door/status",  # -> "open" / "closed" / "moving" / "unknown"
    "stop": "/stop",                # -> "stopping"
    "nano_status": "/status",       # last Nano reply: idle/pending/moving/done/error/busy/stopping/timeout
    "temp_up": "/temp/up",          # ?steps=N: presses the up button N times (in the background)
    "temp_down": "/temp/down",      # ?steps=N
    "temp_status": "/temp/status",  # -> the oven's temperature setting, as text
}
_http = urllib.request.build_opener(urllib.request.ProxyHandler({}))  # talk to the ESP32 directly, never via a proxy


class Oven:
    def __init__(self, name):
        if name not in config.OVENS:
            raise ValueError(f"no oven '{name}' in config.OVENS")
        self.name = name
        self.host, self.key = config.OVENS[name]["host"], config.OVENS[name]["key"]

    def _get(self, endpoint, timeout=5, **params):
        url = f"http://{self.host}{ENDPOINTS[endpoint]}?{urllib.parse.urlencode({'key': self.key, **params})}"
        try:
            with _http.open(url, timeout=timeout) as r:
                return r.read().decode(errors="replace").strip()
        except urllib.error.HTTPError as e:
            raise RuntimeError(f"{self.name} {endpoint}: HTTP {e.code} {e.read().decode(errors='replace').strip()}") \
                from None
        except (urllib.error.URLError, OSError) as e:
            raise RuntimeError(f"{self.name} not reachable at {self.host}: {e}") from None

    def door(self, timeout=5):
        """'open', 'closed', 'moving' or 'unknown' (as stored by the ESP32, not measured)."""
        return self._get("door_status", timeout).lower()

    def temp(self, timeout=5):
        """The oven's temperature setting in °C (as counted by the ESP32 from its button presses)."""
        text = self._get("temp_status", timeout)
        m = re.search(r"-?\d+(?:\.\d+)?", text)
        if not m:
            raise RuntimeError(f"{self.name}: can't read a temperature from '{text}'")
        return float(m.group())

    def set_temp(self, target, log=print):
        """Press up/down until the setting is target °C, then check it."""
        now = self.temp()
        steps = round((target - now) / config.OVEN_TEMP_STEP)
        if now + steps * config.OVEN_TEMP_STEP != target:
            raise RuntimeError(f"{self.name}: can't reach {target:g} °C from {now:g} °C in {config.OVEN_TEMP_STEP} °C steps")
        if steps == 0:
            log(f"   {self.name} already at {target:g} °C")
            return
        log(f"-> {self.name} temperature {now:g} -> {target:g} °C ({abs(steps)} presses)")
        while steps:
            n = max(-20, min(20, steps))  # the ESP32 takes at most 50 per call; keep calls short
            self._get("temp_up" if n > 0 else "temp_down", steps=abs(n))
            time.sleep(abs(n) * config.OVEN_PRESS_TIME + 0.3)  # the ESP32 presses in the background
            steps -= n
        if self.temp() != target:
            raise RuntimeError(f"{self.name} temperature is {self.temp():g} °C, not {target:g} °C after pressing")

    def open(self, log=print):
        self._move("open", "open", log)

    def close(self, log=print):
        self._move("close", "closed", log)

    def stop(self):
        self._get("stop", timeout=2)

    def _move(self, action, target, log):
        log(f"-> {self.name} door {action}: {self._get('door_' + action)}")
        deadline = time.time() + config.OVEN_DOOR_TIMEOUT
        while time.time() < deadline:
            state = self.door()
            if state == target:
                log(f"   {self.name} door is {state}")
                return
            if state != "moving":  # the move ended without reaching the target (Nano ERR/BUSY, stop or timeout)
                raise RuntimeError(f"{self.name} door ended up '{state}' instead of '{target}' "
                                   f"(Nano status: {self._get('nano_status')})")
            time.sleep(0.5)
        raise RuntimeError(f"{self.name} door still moving after {config.OVEN_DOOR_TIMEOUT} s "
                           f"(Nano status: {self._get('nano_status')})")
