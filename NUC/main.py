"""MVP4 recipes and planner: one program per crucible, run in parallel on the MiR, the UR5, the ovens and the
dispensers. The web page (web.py) uses this.

A recipe:
    crucible 1
      dispense 5
      heat oven1 10m 1250
      pour plate1
    crucible 2
      dispense 4
      heat oven2 15m 900
      pour plate2

Each crucible lives in its slot under its own dispenser on the MiR. The planner always fetches a crucible whose time
is up first; otherwise it does the next step of the first crucible that can go on (an oven holds one crucible at a
time); otherwise it waits. Where each crucible is and how much is in it is kept in ~/glaslab-data/plant.json, so a
restart (and Morten's page) still knows. Recipes are checked completely before anything moves.
"""
import json
import re
import threading
import time

import config
import dispenser
from ur5.arm import UR5, load

RECIPE_DIR = config.DATA / "recipes"
LOG_DIR = config.DATA / "logs"

HELP = """\
crucible N           start the program for crucible N (config.CRUCIBLES); the lines below belong to it
dispense PULSES      powder from its own dispenser (~1.2 g per pulse) - the crucible stays in its slot
heat OVEN TIME TEMP  e.g. heat oven1 10m 1250: oven to TEMP °C, crucible in, fetched back when TIME is up
pour SPOT            pour it out at a taught pour spot (e.g. plate1 at the end station), then back to its slot
# anything after a hash is a comment"""

MANUAL_HELP = """\
mir MISSION | home | gripper open|close | door OVEN open|close | wait TIME | pause [msg] | say msg | status
dispense C N | load C STATION | fetch C | pour C SPOT      crucible C (C = 1, 2, ...): measure first, then move it
pulse CHANNEL N                                            debug: N pulses on dispenser 1 or 2 - not counted on a crucible
mark C WHERE | empty C                                     fix the record after moving a crucible by hand
pick TARGET | place TARGET                                 plain pick/place for debugging (goes home between)"""


class RecipeError(Exception):
    """Bad command or recipe. Nothing has been sent to the hardware."""


class Aborted(Exception):
    """The operator pressed STOP."""


def parse_line(line):
    """List of tokens (command lowercased), or None for blank/comment lines."""
    line = line.split("#", 1)[0].strip()
    if not line:
        return None
    tokens = line.split()
    tokens[0] = tokens[0].lower()
    if tokens[0] in ("gripper", "door"):
        tokens = [t.lower() for t in tokens]
    return tokens


def parse_duration(text):
    m = re.fullmatch(r"(\d+(?:\.\d+)?)(s|m|min|h)?", text.lower())
    if not m:
        raise RecipeError(f"bad time '{text}' (use e.g. 30, 30s, 5m, 1.5h)")
    return float(m.group(1)) * {"s": 1, "m": 60, "min": 60, "h": 3600}[m.group(2) or "s"]


def parse_temp(text):
    m = re.fullmatch(r"(\d+)(?:°?c)?", text.lower())
    if not m:
        raise RecipeError(f"bad temperature '{text}' (use e.g. 1250)")
    t = int(m.group(1))
    if not 0 < t <= config.OVEN_TEMP_MAX:
        raise RecipeError(f"temperature must be 1..{config.OVEN_TEMP_MAX} °C")
    if t % config.OVEN_TEMP_STEP:
        raise RecipeError(f"temperature must be a multiple of {config.OVEN_TEMP_STEP} °C (one button press)")
    return t


# ------------------------------ plant state ------------------------------

class Plant:
    """Where each crucible is ('slot' = its own slot, or a station name, or '?' after a failed move) and how much
    powder is in it. Saved on every change: Morten's page and a restarted NUC read the same."""

    def __init__(self):
        self.lock = threading.Lock()
        f = config.DATA / "plant.json"
        saved = json.loads(f.read_text()) if f.exists() else {}
        self.crucibles = {c: {"where": "slot", "mg": 0, "status": "in its slot", "line": None, "until": None,
                              "temp": None, "history": [], **saved.get(c, {})} for c in config.CRUCIBLES}

    def update(self, c, **kw):
        with self.lock:
            self.crucibles[c].update(kw)
            config.DATA.mkdir(parents=True, exist_ok=True)
            (config.DATA / "plant.json").write_text(json.dumps(self.crucibles, indent=1))

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.crucibles))


def grams(mg):
    return f"{mg / 1000:g} g"


# --------------------------------- checks --------------------------------

def check_target(name, kind, missions=(), need_mission=True):
    """kind: 'slot', 'station' (oven: tag, not a pour spot) or 'pour'. Raises RecipeError."""
    targets = load("targets")
    if name not in targets:
        raise RecipeError(f"no taught target '{name}'")
    t = targets[name]
    if kind == "slot":
        if UR5.tag(t) is not None:
            raise RecipeError(f"'{name}' is a station, not a slot on the MiR")
        return t
    if UR5.tag(t) is None:
        raise RecipeError(f"'{name}' is a slot, not a station")
    if kind == "pour" and not t.get("pour"):
        raise RecipeError(f"'{name}' is not a pour spot (teach it as one)")
    if kind == "station" and t.get("pour"):
        raise RecipeError(f"'{name}' is a pour spot, not an oven")
    if need_mission:
        if not t.get("mission"):
            raise RecipeError(f"station '{name}' has no MiR mission - set it in Setup (target list)")
        if missions and t["mission"] not in missions:
            raise RecipeError(f"station '{name}': no MiR mission called '{t['mission']}'")
        if "home" not in load("poses"):
            raise RecipeError("no 'home' pose saved - the arm must be tucked in before the MiR drives")
    return t


def check_crucible(c):
    if c not in config.CRUCIBLES:
        raise RecipeError(f"no crucible '{c}' in config.CRUCIBLES (use {', '.join(config.CRUCIBLES)})")
    check_target(config.CRUCIBLES[c]["slot"], "slot")


def check_pulses(text):
    if not text.isdigit() or not 1 <= int(text) <= config.MAX_PULSES:
        raise RecipeError(f"pulses must be 1..{config.MAX_PULSES}")


def check_op(tokens, missions=()):
    """One step of a crucible program."""
    cmd, args = tokens[0], tokens[1:]
    if cmd == "dispense":
        if len(args) != 1:
            raise RecipeError("usage: dispense PULSES")
        check_pulses(args[0])
    elif cmd == "heat":
        if len(args) != 3:
            raise RecipeError("usage: heat OVEN TIME TEMP  (e.g. heat oven1 10m 1250)")
        t = check_target(args[0], "station", missions)
        oven = UR5.oven_of(t)
        if not oven:
            raise RecipeError(f"station '{args[0]}' has no oven linked (Door control when teaching) - can't set its "
                              f"temperature")
        if oven not in config.OVENS:
            raise RecipeError(f"'{args[0]}' uses oven '{oven}', which is not in config.OVENS")
        parse_duration(args[1])
        parse_temp(args[2])
    elif cmd == "pour":
        if len(args) != 1:
            raise RecipeError("usage: pour SPOT")
        check_target(args[0], "pour", missions)
    else:
        raise RecipeError(f"unknown step '{cmd}' (use dispense, heat, pour - or 'crucible N' to start a program)")


def check_recipe_text(text, missions=()):
    """-> (programs, steps, errors). programs: {crucible: [(lineno, tokens)]}; steps: every line in file order
    (headers included, for display); errors: [(lineno, message)]."""
    programs, steps, errors, current = {}, [], [], None
    for lineno, raw in enumerate(text.splitlines(), 1):
        tokens = parse_line(raw)
        if not tokens:
            continue
        try:
            if tokens[0] == "crucible":
                if len(tokens) != 2:
                    raise RecipeError("usage: crucible N")
                check_crucible(tokens[1])
                if tokens[1] in programs:
                    raise RecipeError(f"crucible {tokens[1]} has two programs - put all its steps under one")
                current = tokens[1]
                programs[current] = []
            elif current is None:
                raise RecipeError("start with a 'crucible N' line - every step belongs to a crucible")
            else:
                check_op(tokens, missions)
                programs[current].append((lineno, tokens))
            steps.append((lineno, tokens))
        except RecipeError as e:
            errors.append((lineno, str(e)))
    if not errors and not any(programs.values()):
        errors.append((0, "recipe has no steps"))
    return programs, steps, errors


def check_step(tokens, missions=()):
    """A manual command (dev page). Raises RecipeError."""
    cmd, args = tokens[0], tokens[1:]
    if cmd == "pulse":
        channels = sorted({str(c["channel"]) for c in config.CRUCIBLES.values()})
        if len(args) != 2 or args[0] not in channels:
            raise RecipeError(f"usage: pulse CHANNEL PULSES  (channel {' or '.join(channels)})")
        check_pulses(args[1])
        return
    usage = {"dispense": "dispense C PULSES", "load": "load C STATION", "fetch": "fetch C", "pour": "pour C SPOT",
             "mark": "mark C slot|STATION", "empty": "empty C"}
    if cmd in usage:
        if len(args) != len(usage[cmd].split()) - 1:
            raise RecipeError(f"usage: {usage[cmd]}")
        check_crucible(args[0])
        if cmd == "dispense":
            check_pulses(args[1])
        elif cmd == "load":
            check_target(args[1], "station", missions, need_mission=False)
        elif cmd == "pour":
            check_target(args[1], "pour", missions, need_mission=False)
        elif cmd == "mark" and args[1] != "slot":
            check_target(args[1], "station", need_mission=False)
    elif cmd == "mir":
        if not args:
            raise RecipeError("usage: mir MISSION")
        if "home" not in load("poses"):
            raise RecipeError("no 'home' pose saved - the arm must be tucked in before the MiR drives")
        if missions and " ".join(args) not in missions:
            raise RecipeError(f"no MiR mission called '{' '.join(args)}'")
    elif cmd in ("pick", "place"):
        if len(args) != 1:
            raise RecipeError(f"usage: {cmd} TARGET")
        if args[0] not in load("targets"):
            raise RecipeError(f"no taught target '{args[0]}'")
    elif cmd == "home":
        if args or "home" not in load("poses"):
            raise RecipeError("usage: home (and a saved 'home' pose)")
    elif cmd == "gripper":
        if args not in (["open"], ["close"]):
            raise RecipeError("usage: gripper open | gripper close")
    elif cmd == "door":
        if len(args) != 2 or args[1] not in ("open", "close"):
            raise RecipeError("usage: door OVEN open | door OVEN close")
        if args[0] not in config.OVENS:
            raise RecipeError(f"no oven '{args[0]}' in config.OVENS")
    elif cmd == "wait":
        if len(args) != 1:
            raise RecipeError("usage: wait TIME")
        parse_duration(args[0])
    elif cmd == "status":
        if args:
            raise RecipeError("'status' takes no arguments")
    elif cmd not in ("pause", "say"):
        raise RecipeError(f"unknown command '{cmd}'. Commands: {MANUAL_HELP}")


def list_recipes():
    return sorted(p.stem for p in RECIPE_DIR.glob("*.txt"))


def load_recipe(name, missions=()):
    """Read and check a recipe before anything moves -> (programs, steps)."""
    path = RECIPE_DIR / f"{name}.txt"
    if not path.is_file():
        raise RecipeError(f"recipe not found: {name}")
    programs, steps, errors = check_recipe_text(path.read_text(encoding="utf-8"), missions)
    if errors:
        lineno, msg = errors[0]
        raise RecipeError(f"{name} line {lineno}: {msg}" if lineno else f"{name}: {msg}")
    return programs, steps


# --------------------------------- runner --------------------------------

class Runner:
    def __init__(self, arm, mir, oven, log, abort, wait, plant):
        """arm():   the connected UR5 (connected on first use, so dispensing/door/wait steps don't need the robot)
        mir:    MiR client;  oven(name): Oven client for that oven;  plant: Plant (where the crucibles are)
        abort:  threading.Event set by STOP;  wait(msg): show msg on the page and block until Continue/Done"""
        self.arm, self.mir, self.oven, self.log, self.abort, self.wait = arm, mir, oven, log, abort, wait
        self.plant = plant
        self.wait_until = None
        self.at = None  # MiR mission last run by this runner: no need to drive there again

    def drive(self, mission):
        if mission == self.at:
            return
        self.arm().go("home")  # never drive with the arm out
        self.mir.run_mission(mission, self.log, self.abort.is_set)
        self.at = mission

    def go_to(self, station):
        mission = load("targets")[station].get("mission")
        if mission:
            self.drive(mission)
        else:
            self.log(f"   {station} has no MiR mission - not driving (the MiR must already be parked there)")

    def home(self):
        if "home" in load("poses"):
            self.arm().go("home")

    def sleep(self, seconds):
        self.wait_until = time.time() + seconds
        try:
            while time.time() < self.wait_until:
                if self.abort.is_set():
                    raise Aborted("stopped during wait")
                time.sleep(min(0.2, max(0, self.wait_until - time.time())))
        finally:
            self.wait_until = None

    # ---- what can happen to a crucible ----
    def _need(self, c, where):
        now = self.plant.crucibles[c]["where"]
        if now != where:
            raise RuntimeError(f"crucible {c} is {'in its slot' if now == 'slot' else 'in ' + now}, not "
                               f"{'in its slot' if where == 'slot' else 'in ' + where} - if that's wrong, fix it "
                               f"with 'mark {c} ...' (Manual)")

    def _moving(self, c, src, dst, fn):
        """Run a transfer; if it fails, the crucible's place is unknown until someone checks."""
        self.plant.update(c, where="moving", status=f"moving from {src} to {dst}")
        try:
            fn()
        except BaseException:
            self.plant.update(c, where="?", status=f"CHECK BY HAND: was moving from {src} to {dst}")
            raise

    def dispense(self, c, n):
        self._need(c, "slot")
        self.plant.update(c, status=f"dispensing {n} pulses")
        dispenser.pulse(config.CRUCIBLES[c]["channel"], n, self.log, self.abort.is_set)
        mg = self.plant.crucibles[c]["mg"] + n * config.MG_PER_PULSE
        self.plant.update(c, mg=mg, status=f"in its slot, {grams(mg)}")

    def load_into(self, c, station, temp=None, seconds=None):
        self._need(c, "slot")
        slot = config.CRUCIBLES[c]["slot"]
        if temp is not None:
            self.oven(UR5.oven_of(load("targets")[station])).set_temp(temp, self.log)
        self.go_to(station)
        self._moving(c, "its slot", station, lambda: self.arm().transfer(slot, station))
        until = time.time() + seconds if seconds else None
        self.plant.update(c, where=station, since=time.time(), until=until, temp=temp,
                          status=f"heating in {station}" + (f" at {temp} °C" if temp else "") +
                          (f" until {time.strftime('%H:%M:%S', time.localtime(until))}" if until else ""))
        self.home()

    def fetch(self, c):
        station = self.plant.crucibles[c]["where"]
        if station in ("slot", "?", "moving"):
            raise RuntimeError(f"crucible {c} is not in a station ({station})")
        p = self.plant.crucibles[c]
        self.go_to(station)
        t_out = time.time()
        self._moving(c, station, "its slot", lambda: self.arm().transfer(station, config.CRUCIBLES[c]["slot"]))
        heated = t_out - p.get("since", t_out)
        entry = {"station": station, "temp": p.get("temp"), "seconds": round(heated),
                 "planned": round(p["until"] - p["since"]) if p.get("until") else None, "mg": p["mg"]}
        self.log(f"   crucible {c} was in {station} for {fmt(heated)}" +
                 (f" (planned {fmt(entry['planned'])})" if entry["planned"] else ""))
        self.plant.update(c, where="slot", until=None, temp=None, history=p["history"] + [entry],
                          status=f"in its slot, {grams(p['mg'])}")
        self.home()

    def pour(self, c, spot):
        self._need(c, "slot")
        self.go_to(spot)
        self.plant.update(c, status=f"pouring at {spot}")
        self._moving(c, "its slot", spot, lambda: self.arm().pour(config.CRUCIBLES[c]["slot"], spot))
        self.log(f"   crucible {c}: poured ~{grams(self.plant.crucibles[c]['mg'])} at {spot}")
        self.plant.update(c, where="slot", mg=0, status=f"poured at {spot}, empty")
        self.home()

    # ---- manual commands ----
    def execute(self, tokens):
        cmd, args = tokens[0], tokens[1:]
        if cmd == "mir":
            self.drive(" ".join(args))
        elif cmd == "dispense":
            self.dispense(args[0], int(args[1]))
        elif cmd == "pulse":
            dispenser.pulse(int(args[0]), int(args[1]), self.log, self.abort.is_set)
        elif cmd == "load":
            self.load_into(args[0], args[1])
        elif cmd == "fetch":
            self.fetch(args[0])
        elif cmd == "pour":
            self.pour(args[0], args[1])
        elif cmd == "mark":
            self.plant.update(args[0], where=args[1], until=None, status=f"marked by hand: in {args[1]}")
            self.log(f"crucible {args[0]} marked as in {args[1]}")
        elif cmd == "empty":
            self.plant.update(args[0], mg=0, status="marked by hand: empty")
        elif cmd in ("pick", "place"):
            getattr(self.arm(), cmd)(args[0])
            self.home()
        elif cmd == "home":
            self.arm().go("home")
        elif cmd == "gripper":
            self.arm().gripper(close=args[0] == "close")
        elif cmd == "door":
            oven = self.oven(args[0])
            oven.open(self.log) if args[1] == "open" else oven.close(self.log)
        elif cmd == "wait":
            self.sleep(parse_duration(args[0]))
        elif cmd == "pause":
            self.wait(" ".join(args) or "Paused - press Continue")
        elif cmd == "say":
            self.log(f"note: {' '.join(args)}")
        elif cmd == "status":
            self.log(f"MiR: {self.mir.status()}")
            for name in config.OVENS:
                self.log(f"{name}: door {self.oven(name).door()}, {self.oven(name).temp():g} °C")
            for c, p in self.plant.snapshot().items():
                self.log(f"crucible {c}: {p['status']}")

    # ---- recipes ----
    def run(self, name, programs, steps, progress=lambda i, n, lineno: None):
        """The planner. progress(i, n, lineno): the step (index in steps) being acted on."""
        index = {ln: k for k, (ln, _) in enumerate(steps, 1)}
        n = len(steps)
        for c in programs:
            if self.plant.crucibles[c]["where"] != "slot":
                raise RuntimeError(f"crucible {c} is not in its slot ({self.plant.crucibles[c]['status']}) - "
                                   f"fetch it or mark it in Manual control first")
        self.log(f"recipe {name}: crucibles {', '.join(programs)} (assumed empty at the start)")
        for c in programs:
            self.plant.update(c, mg=0, status="waiting to start", line=None, history=[])
        t0, pos, heating = time.time(), {c: 0 for c in programs}, {}  # heating: c -> (station, end time)

        def act(c, lineno, text):
            progress(index[lineno], n, lineno)
            self.plant.update(c, line=lineno)
            self.log(f"[line {lineno}] crucible {c}: {text}")

        try:
            while True:
                if self.abort.is_set():
                    raise Aborted("stopped by operator")
                now = time.time()
                due = sorted((end, c) for c, (_, end) in heating.items() if now >= end)
                if due:                                      # 1. a crucible whose time is up: fetch it first
                    c = due[0][1]
                    act(c, programs[c][pos[c]][0], f"fetch from {heating[c][0]}")
                    self.fetch(c)
                    del heating[c]
                    pos[c] += 1
                    continue
                busy = {st for st, _ in heating.values()}
                for c, prog in programs.items():             # 2. the next step of the first crucible that can go on
                    if c in heating or pos[c] >= len(prog):
                        continue
                    lineno, t = prog[pos[c]]
                    if t[0] == "heat" and t[1] in busy:
                        continue                             # that oven holds another crucible: try the others
                    act(c, lineno, " ".join(t))
                    if t[0] == "dispense":
                        self.dispense(c, int(t[1]))
                        pos[c] += 1
                    elif t[0] == "pour":
                        self.pour(c, t[1])
                        pos[c] += 1
                    else:
                        secs = parse_duration(t[2])
                        self.load_into(c, t[1], parse_temp(t[3]), secs)
                        heating[c] = (t[1], time.time() + secs)
                    break
                else:
                    if not heating:                          # nothing left to do
                        break
                    self.sleep(min(end for _, end in heating.values()) - time.time())  # 3. wait for the next one
        except (RuntimeError, OSError) as e:
            if self.abort.is_set():
                raise Aborted("stopped by operator") from None
            raise
        for c in programs:
            self.plant.update(c, line=None, status=self.plant.crucibles[c]["status"] + " - program done")
        self.log(f"recipe done in {fmt(time.time() - t0)}")


def fmt(seconds):
    m, s = divmod(round(seconds), 60)
    return f"{m // 60}:{m % 60:02d}:{s:02d}" if m >= 60 else f"{m}:{s:02d}"
