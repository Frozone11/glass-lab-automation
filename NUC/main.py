"""MVP3 recipes: parse, check and run them on the MiR, the UR5 and the oven door. The web page (web.py) uses this.

Recipes are text files, one command per line, kept per device in ~/glaslab-data/recipes/ (a git pull never
touches them). The whole recipe is checked before anything moves.
"""
import re
import time

import config
from ur5.arm import UR5, load

RECIPE_DIR = config.DATA / "recipes"
LOG_DIR = config.DATA / "logs"

HELP = """\
mir MISSION          drive the MiR (a mission made in the MiR web interface); the arm goes home first
pick TARGET          pick a crucible at a taught station or slot (opens/closes the door if the station has one)
place TARGET         place it there
heat SLOT OVEN TIME TEMP  e.g. heat slot1 oven1 10m 1250: sets the oven to TEMP °C, puts the crucible from SLOT
                     into the station OVEN for TIME, then back to SLOT. Consecutive heat lines
                     run as one queue: crucibles in parallel, one per oven, fetched as soon as their time is up
home                 arm to the home pose
gripper open|close
door OVEN open|close door of an oven in config.OVENS, e.g. door oven2 open
wait TIME            e.g. 30, 30s, 5m, 1.5h
pause [message]      wait until Continue is pressed on the page
say message          write a note to the log
status               write MiR and oven status to the log
# anything after a hash is a comment"""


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


def check_step(tokens, missions=()):
    """Raise RecipeError if the step can't run. missions: MiR mission names (empty = MiR not reachable, not checked)."""
    cmd, args = tokens[0], tokens[1:]
    if cmd == "mir":
        if not args:
            raise RecipeError("usage: mir MISSION")
        if "home" not in load("poses"):
            raise RecipeError("no 'home' pose saved - the arm must be tucked in before the MiR drives")
        if missions and " ".join(args) not in missions:
            raise RecipeError(f"no MiR mission called '{' '.join(args)}'")
    elif cmd in ("pick", "place"):
        if len(args) != 1:
            raise RecipeError(f"usage: {cmd} TARGET")
        targets = load("targets")
        if args[0] not in targets:
            raise RecipeError(f"no taught target '{args[0]}'")
        oven = UR5.oven_of(targets[args[0]])
        if oven and oven not in config.OVENS:
            raise RecipeError(f"'{args[0]}' uses oven '{oven}', which is not in config.OVENS")
    elif cmd == "heat":
        if len(args) != 4:
            raise RecipeError("usage: heat SLOT OVEN TIME TEMP  (e.g. heat slot1 oven1 10m 1250)")
        slot, oven, duration, temp = args
        targets = load("targets")
        for name in (slot, oven):
            if name not in targets:
                raise RecipeError(f"no taught target '{name}'")
        if UR5.tag(targets[slot]) is not None:
            raise RecipeError(f"'{slot}' is a station, not a slot on the MiR")
        if UR5.tag(targets[oven]) is None:
            raise RecipeError(f"'{oven}' is a slot, not a station")
        mission = targets[oven].get("mission")
        if not mission:
            raise RecipeError(f"station '{oven}' has no MiR mission - set it in Setup (target list)")
        if missions and mission not in missions:
            raise RecipeError(f"station '{oven}': no MiR mission called '{mission}'")
        if "home" not in load("poses"):
            raise RecipeError("no 'home' pose saved - the arm must be tucked in before the MiR drives")
        oven_name = UR5.oven_of(targets[oven])
        if not oven_name:
            raise RecipeError(f"station '{oven}' has no oven linked (Door control when teaching) - can't set its "
                              f"temperature")
        if oven_name not in config.OVENS:
            raise RecipeError(f"'{oven}' uses oven '{oven_name}', which is not in config.OVENS")
        parse_duration(duration)
        parse_temp(temp)
    elif cmd == "home":
        if args:
            raise RecipeError("'home' takes no arguments")
        if "home" not in load("poses"):
            raise RecipeError("no 'home' pose saved yet")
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
        raise RecipeError(f"unknown command '{cmd}' (use mir, pick, place, heat, home, gripper, door, wait, pause, "
                          f"say, status)")


def check_recipe_text(text, missions=()):
    """-> (steps, errors): steps a list of (lineno, tokens), errors a list of (lineno, message)."""
    steps, errors = [], []
    for lineno, raw in enumerate(text.splitlines(), 1):
        tokens = parse_line(raw)
        if not tokens:
            continue
        try:
            check_step(tokens, missions)
            steps.append((lineno, tokens))
        except RecipeError as e:
            errors.append((lineno, str(e)))
    if not steps and not errors:
        errors.append((0, "recipe has no steps"))
    return steps, errors


def list_recipes():
    return sorted(p.stem for p in RECIPE_DIR.glob("*.txt"))


def load_recipe(name, missions=()):
    """Read and check a recipe before anything moves -> list of (lineno, tokens)."""
    path = RECIPE_DIR / f"{name}.txt"
    if not path.is_file():
        raise RecipeError(f"recipe not found: {name}")
    steps, errors = check_recipe_text(path.read_text(encoding="utf-8"), missions)
    if errors:
        lineno, msg = errors[0]
        raise RecipeError(f"{name} line {lineno}: {msg}" if lineno else f"{name}: {msg}")
    return steps


class Runner:
    def __init__(self, arm, mir, oven, log, abort, wait):
        """arm():   the connected UR5 (connected on first use, so door/wait/say steps don't need the robot)
        mir:    MiR client;  oven(name): Oven client for that oven
        abort:  threading.Event set by STOP
        wait(msg): show msg on the page and block until Continue/Done"""
        self.arm, self.mir, self.oven, self.log, self.abort, self.wait = arm, mir, oven, log, abort, wait
        self.wait_until = None
        self.at = None  # MiR mission last run by this runner: no need to drive there again

    def drive(self, mission):
        if mission == self.at:
            return
        self.arm().go("home")  # never drive with the arm out
        self.mir.run_mission(mission, self.log, self.abort.is_set)
        self.at = mission

    def move(self, action, target):
        getattr(self.arm(), action)(target)
        if "home" in load("poses"):
            self.arm().go("home")

    def heat(self, jobs, progress=lambda job: None):
        """Queue of (lineno, slot, station, seconds, °C). Crucibles ride in their slots on the MiR; each station holds one
        at a time. Fetching a finished crucible always comes first, so nothing heats longer than needed."""
        pending, inside = list(jobs), {}  # inside: station -> (job, time placed)
        self.log(f"heat queue: {len(jobs)} crucible(s)")
        while pending or inside:
            if self.abort.is_set():
                raise Aborted("stopped by operator")
            now = time.time()
            done = [(t + job[3], st) for st, (job, t) in inside.items() if now >= t + job[3]]
            if done:
                station = min(done)[1]
                (lineno, slot, _, secs, _), t_in = inside.pop(station)
                progress(lineno)
                self.log(f"fetch {slot} from {station}")
                self.drive(load("targets")[station]["mission"])
                t_out = time.time()
                self.move("pick", station)
                self.log(f"   {slot} was in {station} for {fmt(t_out - t_in)} (planned {fmt(secs)})")
                self.move("place", slot)
                continue
            out = {job[1] for job, _ in inside.values()}  # slots whose crucible is in an oven
            job = next((j for j in pending if j[2] not in inside and j[1] not in out), None)
            if job:
                pending.remove(job)
                lineno, slot, station, secs, temp = job
                progress(lineno)
                self.log(f"load {slot} into {station} for {fmt(secs)} at {temp} °C")
                self.oven(UR5.oven_of(load("targets")[station])).set_temp(temp, self.log)
                self.drive(load("targets")[station]["mission"])
                self.move("pick", slot)
                self.arm().place(station)
                inside[station] = (job, time.time())  # the clock starts when the crucible is in
                self.log(f"   {slot} in {station}, back at {time.strftime('%H:%M:%S', time.localtime(time.time() + secs))}")
                if "home" in load("poses"):
                    self.arm().go("home")
                continue
            self.sleep(min(t + j[3] for j, t in inside.values()) - time.time())

    def execute(self, tokens):
        cmd, args = tokens[0], tokens[1:]
        if cmd == "mir":
            self.drive(" ".join(args))
        elif cmd == "heat":
            self.heat([(0, args[0], args[1], parse_duration(args[2]), parse_temp(args[3]))])
        elif cmd in ("pick", "place"):
            self.move(cmd, args[0])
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
                self.log(f"{name} door: {self.oven(name).door()}")

    def sleep(self, seconds):
        self.wait_until = time.time() + seconds
        try:
            while time.time() < self.wait_until:
                if self.abort.is_set():
                    raise Aborted("stopped during wait")
                time.sleep(min(0.2, max(0, self.wait_until - time.time())))
        finally:
            self.wait_until = None

    def run(self, name, steps, progress=lambda i, n, lineno: None):
        self.log(f"recipe {name}: {len(steps)} steps")
        t0, i, n = time.time(), 0, len(steps)
        index = {lineno: k for k, (lineno, _) in enumerate(steps, 1)}
        while i < n:
            if self.abort.is_set():
                raise Aborted("stopped by operator")
            lineno, tokens = steps[i]
            group = [steps[i]]
            while tokens[0] == "heat" and i + len(group) < n and steps[i + len(group)][1][0] == "heat":
                group.append(steps[i + len(group)])  # consecutive heat lines: one queue
            progress(i + 1, n, lineno)
            try:
                if tokens[0] == "heat":
                    self.log(f"[{i + 1}-{i + len(group)}/{n}] heat queue")
                    jobs = [(ln, t[1], t[2], parse_duration(t[3]), parse_temp(t[4])) for ln, t in group]
                    self.heat(jobs, lambda ln: progress(index[ln], n, ln))
                else:
                    self.log(f"[{i + 1}/{n}] {' '.join(tokens)}")
                    self.execute(tokens)
            except (RuntimeError, OSError) as e:
                if self.abort.is_set():
                    raise Aborted("stopped by operator") from None
                raise RuntimeError(f"line {lineno}: {e}") from None
            i += len(group)
        self.log(f"recipe done in {time.time() - t0:.0f} s")


def fmt(seconds):
    m, s = divmod(round(seconds), 60)
    return f"{m // 60}:{m % 60:02d}:{s:02d}" if m >= 60 else f"{m}:{s:02d}"
