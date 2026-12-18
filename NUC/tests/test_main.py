"""Recipes and the planner with a fake arm, MiR, ovens and dispenser:  python -m pytest"""
import threading

import pytest

import config
import main
from ur5.arm import save

RECIPE = """
crucible 1
  dispense 2
  heat oven1 0.3 1250
  pour plate1
crucible 2          # the second crucible
  dispense 1
  heat oven2 0.1 900C
  pour plate2
"""


@pytest.fixture(autouse=True)
def data(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "DATA", tmp_path)
    monkeypatch.setattr(config, "OVENS", {"oven1": {}, "oven2": {}})
    save("targets", {"slot1": {"tag": None}, "slot2": {"tag": None},
                     "oven1": {"tag": 1, "oven": "oven1", "mission": "go to oven1"},
                     "oven2": {"tag": 2, "oven": "oven2", "mission": "go to oven2"},
                     "table": {"tag": 4, "mission": "go to table"},
                     "plate1": {"tag": 3, "pour": True, "mission": "go to end"},
                     "plate2": {"tag": 3, "pour": True, "mission": "go to end"}})
    save("poses", {"home": [0] * 6})


class Recorder:
    """Fake arm / MiR / oven: records every call (with its text and number arguments) in one shared list."""
    def __init__(self, calls, name):
        self.calls, self.name = calls, name

    def __getattr__(self, attr):
        return lambda *a, **k: self.calls.append((self.name, attr) + tuple(x for x in a if isinstance(x, (str, int))))


@pytest.fixture
def rig(monkeypatch):
    calls = []
    monkeypatch.setattr(main.dispenser, "pulse", lambda ch, n, log, stopped: calls.append(("disp", ch, n)))
    arm, mir = Recorder(calls, "arm"), Recorder(calls, "mir")
    runner = main.Runner(lambda: arm, mir, lambda name: Recorder(calls, name), lambda line: None,
                         threading.Event(), lambda msg: "next", main.Plant())
    return runner, calls


def interesting(calls):
    return [c for c in calls if c[1] not in ("go",)]  # leave out the arm going home


def test_good_recipe():
    programs, steps, errors = main.check_recipe_text(RECIPE, missions=["go to oven1", "go to oven2", "go to end"])
    assert errors == []
    assert list(programs) == ["1", "2"]
    assert [t for _, t in programs["1"]] == [["dispense", "2"], ["heat", "oven1", "0.3", "1250"], ["pour", "plate1"]]
    assert steps[0] == (2, ["crucible", "1"]) and len(steps) == 8                  # headers shown too


@pytest.mark.parametrize("text, error", [
    ("dispense 2", "start with a 'crucible N' line"),
    ("crucible 7", "no crucible '7'"),
    ("crucible 1\ncrucible 1", "two programs"),
    ("crucible 1\ndispense 0", "pulses must be 1..50"),
    ("crucible 1\ndispense lots", "pulses must be"),
    ("crucible 1\nheat oven1 10m", "usage: heat OVEN TIME TEMP"),
    ("crucible 1\nheat plate1 10m 1200", "is a pour spot, not an oven"),
    ("crucible 1\nheat slot2 10m 1200", "is a slot, not a station"),
    ("crucible 1\nheat table 10m 1200", "no oven linked"),
    ("crucible 1\nheat oven1 10m 1225", "multiple of 50"),
    ("crucible 1\npour oven1", "not a pour spot"),
    ("crucible 1\nstir 5", "unknown step 'stir'"),
    ("# nothing", "recipe has no steps"),
])
def test_bad_recipes(text, error):
    errors = main.check_recipe_text(text)[2]
    assert errors and error in errors[0][1]


def test_missing_mission_and_unknown_mission():
    save("targets", {"slot1": {"tag": None}, "oven1": {"tag": 1, "oven": "oven1"}})
    assert "has no MiR mission" in main.check_recipe_text("crucible 1\nheat oven1 1m 1200")[2][0][1]


def test_planner_runs_two_crucibles_in_parallel(rig):
    runner, calls = rig
    programs, steps, _ = main.check_recipe_text(RECIPE)
    runner.run("test", programs, steps)
    assert interesting(calls) == [
        ("disp", 1, 2),
        ("oven1", "set_temp", 1250), ("mir", "run_mission", "go to oven1"), ("arm", "transfer", "slot1", "oven1"),
        ("disp", 2, 1),                                                          # crucible 2 goes on meanwhile
        ("oven2", "set_temp", 900), ("mir", "run_mission", "go to oven2"), ("arm", "transfer", "slot2", "oven2"),
        ("arm", "transfer", "oven2", "slot2"),                                   # 2 is done first, MiR already there
        ("mir", "run_mission", "go to end"), ("arm", "pour", "slot2", "plate2"),
        ("mir", "run_mission", "go to oven1"), ("arm", "transfer", "oven1", "slot1"),
        ("mir", "run_mission", "go to end"), ("arm", "pour", "slot1", "plate1")]
    p = runner.plant.snapshot()
    assert p["1"]["where"] == p["2"]["where"] == "slot" and p["1"]["mg"] == 0     # poured: empty again
    assert p["1"]["history"][0]["mg"] == 2400 and p["1"]["history"][0]["temp"] == 1250
    assert p["1"]["history"][0]["planned"] == 0                                  # 0.3 s rounds to 0
    i = calls.index(("mir", "run_mission", "go to oven1"))
    assert calls[i - 1] == ("arm", "go", "home")                                 # arm tucked in before driving


def test_same_oven_one_after_the_other(rig):
    runner, calls = rig
    programs, steps, _ = main.check_recipe_text("crucible 1\nheat oven1 0.1 1200\ncrucible 2\nheat oven1 0.1 1200")
    runner.run("test", programs, steps)
    moves = [c[2:] for c in calls if c[1] == "transfer"]
    assert moves == [("slot1", "oven1"), ("oven1", "slot1"), ("slot2", "oven1"), ("oven1", "slot2")]


def test_crucible_must_start_in_its_slot(rig):
    runner, calls = rig
    runner.plant.update("1", where="oven1")
    programs, steps, _ = main.check_recipe_text("crucible 1\ndispense 1")
    with pytest.raises(RuntimeError, match="crucible 1 is not in its slot"):
        runner.run("test", programs, steps)
    assert calls == []


def test_failed_move_leaves_the_crucible_unknown(rig):
    runner, calls = rig

    class Broken:
        def transfer(self, a, b):
            raise RuntimeError("tag 1 not visible")

        def go(self, name):
            pass
    runner.arm = lambda: Broken()
    with pytest.raises(RuntimeError, match="tag 1 not visible"):
        runner.load_into("1", "oven1")
    assert runner.plant.crucibles["1"]["where"] == "?"
    assert "CHECK BY HAND" in runner.plant.crucibles["1"]["status"]
    with pytest.raises(RuntimeError, match="not in its slot"):
        runner.dispense("1", 1)                                                  # nothing happens until it's fixed
    runner.execute(["mark", "1", "slot"])
    runner.dispense("1", 1)
    assert runner.plant.crucibles["1"]["mg"] == 1200


def test_plant_survives_a_restart(rig):
    runner, _ = rig
    runner.plant.update("2", where="oven2", mg=3600)
    again = main.Plant()
    assert again.crucibles["2"]["where"] == "oven2" and again.crucibles["2"]["mg"] == 3600


def test_stop_while_waiting_for_an_oven(rig):
    runner, calls = rig
    threading.Timer(0.3, runner.abort.set).start()
    programs, steps, _ = main.check_recipe_text("crucible 1\nheat oven1 30 1200")
    with pytest.raises(main.Aborted):
        runner.run("test", programs, steps)
    assert runner.plant.crucibles["1"]["where"] == "oven1"                       # it really is still in there


@pytest.mark.parametrize("line, error", [
    ("dispense 1", "usage: dispense C PULSES"),
    ("dispense 3 2", "no crucible '3'"),
    ("load 1 plate1", "is a pour spot"),
    ("pour 1 oven1", "not a pour spot"),
    ("mark 1 nowhere", "no taught target"),
    ("heat 1 oven1", "unknown command 'heat'"),
    ("pulse 3 2", "usage: pulse CHANNEL PULSES"),
    ("pulse 1 99", "pulses must be 1..50"),
])
def test_bad_manual_commands(line, error):
    with pytest.raises(main.RecipeError, match=error):
        main.check_step(main.parse_line(line))


def test_manual_load_without_mission_does_not_drive(rig):
    runner, calls = rig
    save("targets", {"slot1": {"tag": None}, "oven1": {"tag": 1, "oven": "oven1"}})
    main.check_step(["load", "1", "oven1"])                                      # allowed by hand
    runner.execute(["load", "1", "oven1"])
    assert not [c for c in calls if c[0] == "mir"] and runner.plant.crucibles["1"]["where"] == "oven1"


def test_debug_pulse_is_not_counted_on_a_crucible(rig):
    runner, calls = rig
    main.check_step(["pulse", "2", "4"])
    runner.execute(["pulse", "2", "4"])
    assert calls == [("disp", 2, 4)]
    assert runner.plant.crucibles["2"]["mg"] == 0
