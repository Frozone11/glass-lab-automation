"""Powder dispensers on the MiR: one ESP32 with two channels. /pulseN opens dispenser N for 200 ms and replies at once;
a pulse while that channel is still open gets HTTP 409. /api/status: servoN, pulsesN, ... for both channels."""
import json
import time
import urllib.error
import urllib.parse
import urllib.request

import config

_http = urllib.request.build_opener(urllib.request.ProxyHandler({}))  # talk to the ESP32 directly, never via a proxy


def _get(path, timeout=5):
    url = f"http://{config.DISPENSER_HOST}{path}?{urllib.parse.urlencode({'key': config.DISPENSER_KEY})}"
    try:
        with _http.open(url, timeout=timeout) as r:
            return r.read().decode(errors="replace").strip()
    except urllib.error.HTTPError as e:
        raise RuntimeError(f"dispenser {path}: HTTP {e.code} {e.read().decode(errors='replace').strip()}") from None
    except (urllib.error.URLError, OSError) as e:
        raise RuntimeError(f"dispenser not reachable at {config.DISPENSER_HOST}: {e}") from None


def pulse(channel, n, log=print, stopped=lambda: False):
    """n pulses on one channel, PULSE_GAP apart (200 ms pulse + servo travel + margin)."""
    log(f"-> dispenser {channel}: {n} pulse(s) (~{n * config.MG_PER_PULSE / 1000:g} g)")
    for i in range(n):
        if stopped():
            raise RuntimeError(f"stopped by user after {i} of {n} pulses")
        _get(f"/pulse{channel}")
        time.sleep(config.PULSE_GAP)


def status(timeout=5):
    return json.loads(_get("/api/status", timeout))
