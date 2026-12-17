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
        raise RecipeError(f"unknown command '{cmd}' (use mir, pick, place, home, gripper, door, wait, pause, say, "
                          f"status)")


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

    def execute(self, tokens):
        cmd, args = tokens[0], tokens[1:]
        if cmd == "mir":
            self.arm().go("home")  # never drive with the arm out
            self.mir.run_mission(" ".join(args), self.log, self.abort.is_set)
        elif cmd in ("pick", "place"):
            getattr(self.arm(), cmd)(args[0])
            if "home" in load("poses"):
                self.arm().go("home")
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
        t0 = time.time()
        for i, (lineno, tokens) in enumerate(steps, 1):
            if self.abort.is_set():
                raise Aborted("stopped by operator")
            progress(i, len(steps), lineno)
            self.log(f"[{i}/{len(steps)}] {' '.join(tokens)}")
            try:
                self.execute(tokens)
            except (RuntimeError, OSError) as e:
                if self.abort.is_set():
                    raise Aborted("stopped by operator") from None
                raise RuntimeError(f"line {lineno}: {e}") from None
        self.log(f"recipe done in {time.time() - t0:.0f} s")
