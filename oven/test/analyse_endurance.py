#!/usr/bin/env python3
"""Analyse an endurance-test log from endurance_test.py.

Writes a Markdown summary next to the CSV file, for example
    endurance_20261202_092808.csv  ->  endurance_20261202_092808_summary.md
The summary lists every cycle and the numbers used in the report.
GitHub shows the .md file as a formatted page.
Only the Python standard library is used (Python 3.10 or newer).

Usage:
    uv run oven/tests/analyse_endurance.py oven/tests/results/endurance_20261202_092808.csv
    uv run oven/tests/analyse_endurance.py log.csv --slow 7.0   # threshold for a "slow" stroke
"""
import argparse
import csv
import statistics as st
from datetime import datetime
from pathlib import Path


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["cycle"] = int(r["cycle"])
        r["duration_s"] = float(r["duration_s"])
        r["time"] = datetime.fromisoformat(r["time"])
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("csv", help="log file from endurance_test.py")
    p.add_argument("--slow", type=float, default=7.0, help="threshold in s for a slow stroke (default 7.0)")
    a = p.parse_args()

    src = Path(a.csv)
    rows = load(src)
    cycles = sorted({r["cycle"] for r in rows})
    by_cycle = {c: {r["action"]: r for r in rows if r["cycle"] == c} for c in cycles}
    failed = [c for c in cycles if any(r["result"].lower() != "pass" for r in by_cycle[c].values())]
    completed = sum(1 for c in cycles if c not in failed and set(by_cycle[c]) == {"open", "close"})

    out = []
    w = out.append
    w("# Endurance test")
    w("")
    w("## Cycles")
    w("")
    w("| Cycle | Open [s] | Close [s] | Result |")
    w("|---:|---:|---:|---|")
    for c in cycles:
        o, cl = by_cycle[c].get("open"), by_cycle[c].get("close")
        ot = f"{o['duration_s']:.1f}" if o else "-"
        ct = f"{cl['duration_s']:.1f}" if cl else "-"
        w(f"| {c} | {ot} | {ct} | {'fail' if c in failed else 'pass'} |")
    w("")
    w("## Summary")
    w("")
    w(f"Cycles without failure: {completed} / {len(cycles)}  ")
    w(f"Failures: {len(failed)}")
    w("")
    w("| | Mean [s] | Min [s] | Max [s] | Std. dev. [s] |")
    w("|---|---:|---:|---:|---:|")
    slow_lines = []
    for action in ("open", "close"):
        d = [r["duration_s"] for r in rows if r["action"] == action and r["result"].lower() == "pass"]
        if not d:
            continue
        w(f"| {action.capitalize()} | {st.mean(d):.2f} | {min(d):.1f} | {max(d):.1f} | {st.stdev(d):.2f} |")
        slow = sorted(x for x in d if x > a.slow)
        if slow:
            slow_lines.append(f"{action.capitalize()} strokes over {a.slow:.1f} s: {', '.join(f'{x:.1f}' for x in slow)}")
    if slow_lines:
        w("")
        for line in slow_lines:
            w(line + "  ")
    text = "\n".join(out) + "\n"
    dst = src.with_name(src.stem + "_summary.md")
    dst.write_text(text, encoding="utf-8")
    print(text)
    print(f"Written to: {dst}")


if __name__ == "__main__":
    main()