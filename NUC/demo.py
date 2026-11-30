"""Demos: short typed recipes for showing what the system can do, one command per line.

    mir <mission name>        drive the MiR (the arm goes home first)
    pick <target>             pick at a taught target (opens/closes the oven door if the target has one)
    place <target>            place at a taught target
    place <target> shift X Y  ... with the spot moved X, Y mm sideways (gripper's own axes) - accuracy tests
    door open|close <oven>    move an oven door by hand
    home                      arm to the home pose
    wait <seconds>            pause
    ask <message>             pause until Continue is pressed on the page (e.g. "park the MiR at the left edge")
    # anything after a hash is a comment
"""
import time

import config
from ur5.arm import load


def parse(text, missions=()):
    """-> list of (line number, command, argument). Raises ValueError naming the first bad line.
    missions: MiR mission names, checked when known (empty = MiR not reachable, not checked)."""
    targets, ovens = load("targets"), config.OVENS
    steps = []
    for n, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#")[0].strip()
        if not line:
            continue
        cmd, _, arg = line.partition(" ")
        cmd, arg = cmd.lower(), arg.strip()
        if cmd == "mir":
            if not arg:
                raise ValueError(f"line {n}: mir needs a mission name")
            if missions and arg not in missions:
                raise ValueError(f"line {n}: no MiR mission called '{arg}'")
        elif cmd in ("pick", "place"):
            words = arg.split()
            shift = (0.0, 0.0)
            if len(words) == 4 and words[1] == "shift":
                try:
                    shift = (float(words[2]), float(words[3]))
                except ValueError:
                    raise ValueError(f"line {n}: use '{cmd} <target> shift <x mm> <y mm>'") from None
                if max(map(abs, shift)) > 60:
                    raise ValueError(f"line {n}: shift at most 60 mm")
            elif len(words) != 1:
                raise ValueError(f"line {n}: use '{cmd} <target>' or '{cmd} <target> shift <x mm> <y mm>'")
            if words[0] not in targets:
                raise ValueError(f"line {n}: no taught target '{words[0]}'")
            arg = (words[0], shift)
        elif cmd == "door":
            how, _, oven = arg.partition(" ")
            if how not in ("open", "close") or oven.strip() not in ovens:
                raise ValueError(f"line {n}: use 'door open <oven>' or 'door close <oven>' "
                                 f"(ovens: {', '.join(ovens) or 'none'})")
            arg = (how, oven.strip())
        elif cmd == "home":
            if "home" not in load("poses"):
                raise ValueError(f"line {n}: no 'home' pose saved yet")
        elif cmd == "ask":
            if not arg:
                raise ValueError(f"line {n}: ask needs a message")
        elif cmd == "wait":
            try:
                arg = float(arg)
            except ValueError:
                raise ValueError(f"line {n}: wait needs a number of seconds") from None
            if not 0 < arg <= 3600:
                raise ValueError(f"line {n}: wait 0-3600 s")
        else:
            raise ValueError(f"line {n}: unknown command '{cmd}' (use mir, pick, place, door, home, wait, ask)")
        steps.append((n, cmd, arg))
    if not steps:
        raise ValueError("the recipe is empty")
    return steps


def text(cmd, arg):
    """A step back as a line, for the log."""
    if cmd in ("pick", "place"):
        target, (x, y) = arg
        return f"{cmd} {target}" + (f" shift {x:g} {y:g}" if x or y else "")
    if cmd == "door":
        return f"door {arg[0]} {arg[1]}"
    return f"{cmd} {arg}".rstrip()


def run(ur, steps, jobs, mir, oven):
    """Run parsed steps in order on a connected UR5. mir: a MiR client, oven: Oven class (passed in for tests).
    jobs.step tells the page which step is running."""
    for i, (n, cmd, arg) in enumerate(steps):
        if jobs.stop_requested:
            raise RuntimeError("stopped by user")
        jobs.step = i
        jobs.say(f"step {i + 1}/{len(steps)}: {text(cmd, arg)}")
        if cmd == "mir":
            ur.go("home")  # never drive with the arm out
            mir.run_mission(arg, ur.log, lambda: jobs.stop_requested)
        elif cmd in ("pick", "place"):
            target, shift = arg
            getattr(ur, cmd)(target, shift)
            if "home" in load("poses"):
                ur.go("home")
        elif cmd == "door":
            how, name = arg
            getattr(oven(name), "open" if how == "open" else "close")(ur.log)
        elif cmd == "home":
            ur.go("home")
        elif cmd == "ask":
            ur.wait(arg)
        elif cmd == "wait":
            end = time.time() + arg
            while time.time() < end:
                if jobs.stop_requested:
                    raise RuntimeError("stopped by user")
                time.sleep(0.2)
    jobs.step = len(steps)  # all done
