#!/usr/bin/env python3
"""Open the oven door, wait so the open angle can be measured, then close it again.

Usage (from the repo root, on the MiR network):
    uv run oven/test/open_door.py
    uv run oven/test/open_door.py --no-close     # leave the door open
    uv run oven/test/open_door.py --force        # open even if the controller does not report 'closed'
"""
import argparse
import time
import urllib.parse
import urllib.request

_http = urllib.request.build_opener(urllib.request.ProxyHandler({}))  # talk to the ESP32 directly


def get(host, key, path, **params):
    query = urllib.parse.urlencode({**params, "key": key})
    with _http.open(f"http://{host}{path}?{query}", timeout=5) as r:
        return r.read().decode(errors="replace").strip()


def move(host, key, action, target, timeout, **params):
    get(host, key, f"/door/{action}", **params)
    deadline = time.monotonic() + timeout
    state = "moving"
    while time.monotonic() < deadline:
        time.sleep(0.2)
        state = get(host, key, "/door/status").lower()
        if state != "moving":
            break
    if state != target:
        raise SystemExit(f"Door did not reach '{target}' (state: {state})")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="192.168.12.50")
    p.add_argument("--key", default="oven_control")
    p.add_argument("--timeout", type=float, default=30, help="s per stroke")
    p.add_argument("--force", action="store_true", help="send a forced open regardless of reported state")
    p.add_argument("--no-close", action="store_true", help="leave the door open when done")
    a = p.parse_args()

    state = get(a.host, a.key, "/door/status").lower()
    if state == "open":
        print("Door already reports 'open'.")
    else:
        force = a.force
        if state != "closed" and not force:
            # No position sensor: after a reset the controller reports e.g. 'unknown' even if the door is shut.
            print(f"Controller reports '{state}', not 'closed' (normal after a power-up or reset).")
            input("Make sure the door is FULLY CLOSED, then press Enter to send a forced open (Ctrl+C to abort)... ")
            force = True
        print("Opening door...")
        move(a.host, a.key, "open", "open", a.timeout, **({"force": "1"} if force else {}))
        print("Door is open. Measure the angle now.")

    if a.no_close:
        return
    input("Press Enter to close the door... ")
    move(a.host, a.key, "close", "closed", a.timeout)
    print("Door closed.")


if __name__ == "__main__":
    main()
