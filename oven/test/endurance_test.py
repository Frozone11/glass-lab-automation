#!/usr/bin/env python3
"""MVP1 endurance test: N open-close cycles of the oven door over the ESP32 HTTP API.

Writes one CSV row per stroke, so the result can go straight into the report.
Only the Python standard library is used.

Usage (from the repo root, on the MiR network):
    uv run oven/test/endurance_test.py                      # 50 cycles, no manual check
    uv run oven/test/endurance_test.py --check              # operator confirms each end position
    uv run oven/test/endurance_test.py --cycles 5 --host 192.168.12.50 --key oven_control

A stroke fails if the controller does not report the target state within the timeout,
if any request fails, or (with --check) if the operator answers "n".
The test stops at the first failure.
"""
import argparse
import csv
import time
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime
from pathlib import Path

_http = urllib.request.build_opener(urllib.request.ProxyHandler({}))  # talk to the ESP32 directly


def get(host, key, path, **params):
    query = urllib.parse.urlencode({**params, "key": key})
    with _http.open(f"http://{host}{path}?{query}", timeout=5) as r:
        return r.read().decode(errors="replace").strip()


def stroke(host, key, action, target, timeout):
    """Send one door command and wait for the target state. Returns (ok, seconds, state, nano)."""
    start = time.monotonic()
    get(host, key, f"/door/{action}")
    state = "?"
    while time.monotonic() - start < timeout:
        time.sleep(0.2)
        state = get(host, key, "/door/status").lower()
        if state == target:
            return True, time.monotonic() - start, state, get(host, key, "/status")
        if state != "moving":
            break
    return False, time.monotonic() - start, state, get(host, key, "/status")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="192.168.12.50")
    p.add_argument("--key", default="oven_control")
    p.add_argument("--cycles", type=int, default=50)
    p.add_argument("--timeout", type=float, default=30, help="s per stroke")
    p.add_argument("--pause", type=float, default=1.0, help="s between strokes")
    p.add_argument("--check", action="store_true", help="ask the operator to confirm each end position")
    p.add_argument("--out", default=f"endurance_{datetime.now():%Y%m%d_%H%M%S}.csv")
    a = p.parse_args()

    # Door moves are relative (fixed step count), so the start position must be known.
    if get(a.host, a.key, "/door/status").lower() != "closed":
        print("The controller does not report 'closed'.")
        print("Move the door by hand to the FULLY CLOSED position. The script then sends a forced open and a close,")
        print("so the controller and the door agree on the position.")
        input("Press Enter when the door is fully closed... ")
        for action, target, params in (("open", "open", {"force": "1"}), ("close", "closed", {})):
            get(a.host, a.key, f"/door/{action}", **params)
            deadline = time.monotonic() + a.timeout
            while get(a.host, a.key, "/door/status").lower() == "moving" and time.monotonic() < deadline:
                time.sleep(0.2)
            state = get(a.host, a.key, "/door/status").lower()
            if state != target:
                raise SystemExit(f"Could not reach a closed start state ({action}: state {state})")
    input("Door is closed. Press Enter to start the test... ")

    failures = 0
    completed = 0
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["cycle", "action", "time", "duration_s", "reported_state", "nano_status", "visual_ok", "result"])
        for cycle in range(1, a.cycles + 1):
            for action, target in (("open", "open"), ("close", "closed")):
                stamp = datetime.now().isoformat(timespec="seconds")
                try:
                    ok, dur, state, nano = stroke(a.host, a.key, action, target, a.timeout)
                except (urllib.error.URLError, OSError) as e:
                    ok, dur, state, nano = False, 0.0, f"request failed: {e}", ""
                visual = ""
                if ok and a.check:
                    visual = input(f"  cycle {cycle} {action}: door fully {target}? [Y/n] ").strip().lower() or "y"
                    ok = visual == "y"
                result = "pass" if ok else "FAIL"
                w.writerow([cycle, action, stamp, f"{dur:.1f}", state, nano, visual, result])
                f.flush()
                print(f"cycle {cycle:3d} {action:5s} {dur:5.1f} s  {state:8s} {result}")
                if not ok:
                    failures += 1
                    break
                time.sleep(a.pause)
            if failures:
                break
            completed += 1

    print(f"\n{completed}/{a.cycles} cycles without failure. Log: {Path(a.out).resolve()}")


if __name__ == "__main__":
    main()
