"""Recipes: checking and running with a fake arm, MiR and oven:  python -m pytest"""
import threading

import pytest

import config
import main
from ur5.arm import save


@pytest.fixture(autouse=True)
def data(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "DATA", tmp_path)
    monkeypatch.setattr(config, "OVENS", {"oven1": {}, "oven2": {}})
    save("targets", {"oven1": {"tag": 1, "oven": "oven1", "mission": "go to oven1"},
                     "oven2": {"tag": 2, "oven": "oven2", "mission": "go to oven2"},
                     "table": {"tag": 3, "mission": "go to table"}, "nomis": {"tag": 4, "oven": "oven1"},
                     "slot1": {"tag": None}, "slot2": {"tag": None}})
    save("poses", {"home": [0] * 6})


RECIPE = """
mir go to oven1      # mission names keep their spaces and case
pick slot1
place oven1
door oven2 close
gripper open
wait 0.1
pause check the crucible
say done
home
"""


def test_good_recipe():
    steps, errors = main.check_recipe_text(RECIPE, missions=["go to oven1"])
    assert errors == []
    assert [t for _, t in steps][:3] == [["mir", "go", "to", "oven1"], ["pick", "slot1"], ["place", "oven1"]]
    assert steps[0][0] == 2                                    # line numbers from the file


@pytest.mark.parametrize("line, error", [
    ("jump", "unknown command 'jump'"),
    ("pick oven9", "no taught target 'oven9'"),
    ("pick", "usage: pick TARGET"),
    ("mir go to mars", "no MiR mission called 'go to mars'"),
    ("door wiggle", "usage: door OVEN open"),
    ("door oven1", "usage: door OVEN open"),
    ("door oven9 open", "no oven 'oven9'"),
    ("gripper", "usage: gripper open"),
    ("wait soon", "bad time"),
    ("home now", "takes no arguments"),
])
def test_bad_lines(line, error):
    _, errors = main.check_recipe_text(line, missions=["go to oven1"])
    assert error in errors[0][1]


def test_missions_not_checked_when_mir_unreachable():
    assert main.check_recipe_text("mir anywhere", missions=[])[1] == []


def test_mir_and_home_need_a_home_pose():
    save("poses", {})
    assert "no 'home' pose" in main.check_recipe_text("mir go to oven1")[1][0][1]
    assert "no 'home' pose" in main.check_recipe_text("home")[1][0][1]


def test_target_linked_to_a_removed_oven():
    save("targets", {"oven3": {"tag": 3, "oven": "oven3"}})
    assert "uses oven 'oven3', which is not in config.OVENS" in main.check_recipe_text("pick oven3")[1][0][1]


def test_empty_recipe():
    assert main.check_recipe_text("# only a comment\n")[1] == [(0, "recipe has no steps")]


class Recorder:
    """Fake arm / MiR / oven: records every call in one shared list."""
    def __init__(self, calls, name):
        self.calls, self.name = calls, name

    def __getattr__(self, attr):
        return lambda *a, **k: self.calls.append((self.name, attr) + tuple(x for x in a if isinstance(x, (str, int))))


def test_runner_order():
    calls = []
    arm, mir = Recorder(calls, "arm"), Recorder(calls, "mir")
    oven = lambda name: Recorder(calls, name)
    prompts = []
    runner = main.Runner(lambda: arm, mir, oven, lambda line: None, threading.Event(),
                         lambda msg: prompts.append(msg) or "next")
    steps, _ = main.check_recipe_text(RECIPE)
    runner.run("test", steps)
    assert calls == [("arm", "go", "home"), ("mir", "run_mission", "go to oven1"),   # arm home before driving
                     ("arm", "pick", "slot1"), ("arm", "go", "home"),
                     ("arm", "place", "oven1"), ("arm", "go", "home"),
                     ("oven2", "close"), ("arm", "gripper"), ("arm", "go", "home")]
    assert prompts == ["check the crucible"]


def test_stop_during_wait():
    abort = threading.Event()
    runner = main.Runner(None, None, None, lambda line: None, abort, None)
    threading.Timer(0.1, abort.set).start()
    with pytest.raises(main.Aborted):
        runner.run("test", [(1, ["wait", "10"])])


def test_hardware_error_names_the_line():
    class Broken:
        def go(self, name):
            raise RuntimeError("protective stop")
    runner = main.Runner(lambda: Broken(), None, None, lambda line: None, threading.Event(), None)
    with pytest.raises(RuntimeError, match="line 7: protective stop"):
        runner.run("test", [(7, ["home"])])


def queue_runner(calls):
    arm, mir = Recorder(calls, "arm"), Recorder(calls, "mir")
    return main.Runner(lambda: arm, mir, lambda name: Recorder(calls, name), lambda line: None, threading.Event(), None)


def moves(calls):
    """Only the interesting calls: drives, picks and places (not the go-home after each)."""
    return [c[1:] for c in calls if c[1] in ("run_mission", "pick", "place")]


def test_heat_two_crucibles_in_parallel_shortest_fetched_first():
    calls = []
    steps, errors = main.check_recipe_text("say go\nheat slot1 oven1 0.4 1250\nheat slot2 oven2 0.1 900C\nsay end")
    assert errors == []
    queue_runner(calls).run("test", steps)
    assert moves(calls) == [
        ("run_mission", "go to oven1"), ("pick", "slot1"), ("place", "oven1"),        # load 1
        ("run_mission", "go to oven2"), ("pick", "slot2"), ("place", "oven2"),        # load 2 while 1 heats
        ("pick", "oven2"), ("place", "slot2"),                                        # 2 is done first; already here
        ("run_mission", "go to oven1"), ("pick", "oven1"), ("place", "slot1")]        # then 1
    sets = [c for c in calls if c[1] == "set_temp"]
    assert sets == [("oven1", "set_temp", 1250), ("oven2", "set_temp", 900)]        # one per load, its own oven
    assert calls.index(("oven1", "set_temp", 1250)) < calls.index(("arm", "place", "oven1"))
    i = calls.index(("mir", "run_mission", "go to oven1"))
    assert calls[i - 1] == ("arm", "go", "home")                                      # arm tucked in before driving


def test_heat_same_oven_runs_one_after_the_other():
    calls = []
    steps, _ = main.check_recipe_text("heat slot1 oven1 0.1 1200\nheat slot2 oven1 0.1 1200")
    queue_runner(calls).run("test", steps)
    assert moves(calls) == [("run_mission", "go to oven1"), ("pick", "slot1"), ("place", "oven1"),
                            ("pick", "oven1"), ("place", "slot1"), ("pick", "slot2"), ("place", "oven1"),
                            ("pick", "oven1"), ("place", "slot2")]


def test_heat_same_crucible_twice_waits_for_it_to_come_back():
    calls = []
    steps, _ = main.check_recipe_text("heat slot1 oven1 0.1 1200\nheat slot1 oven2 0.1 1200")
    queue_runner(calls).run("test", steps)
    assert moves(calls) == [("run_mission", "go to oven1"), ("pick", "slot1"), ("place", "oven1"),
                            ("pick", "oven1"), ("place", "slot1"),
                            ("run_mission", "go to oven2"), ("pick", "slot1"), ("place", "oven2"),
                            ("pick", "oven2"), ("place", "slot1")]


def test_heat_queue_progress_and_stop():
    seen, abort = [], threading.Event()
    calls = []
    runner = queue_runner(calls)
    runner.abort = abort
    steps, _ = main.check_recipe_text("say a\nheat slot1 oven1 30 1200\nheat slot2 oven2 30 1200")
    threading.Timer(0.3, abort.set).start()
    with pytest.raises(main.Aborted):
        runner.run("test", steps, lambda i, n, line: seen.append(i))
    assert seen[:4] == [1, 2, 2, 3]                     # step 2 starts the queue; each load shows its own line
    assert ("mir", "run_mission", "go to oven2") in calls  # both loaded before the wait


@pytest.mark.parametrize("line, error", [
    ("heat slot1 oven1 5m", "usage: heat SLOT OVEN TIME TEMP"),
    ("heat oven1 oven2 5m 1200", "'oven1' is a station, not a slot"),
    ("heat slot1 slot2 5m 1200", "'slot2' is a slot, not a station"),
    ("heat slot1 nomis 5m 1200", "station 'nomis' has no MiR mission"),
    ("heat slot1 table 5m 1200", "station 'table' has no oven linked"),
    ("heat slot1 oven1 soon 1200", "bad time"),
    ("heat slot1 oven1 5m hot", "bad temperature"),
    ("heat slot1 oven1 5m 1225", "multiple of 50"),
    ("heat slot1 oven1 5m 9000", "temperature must be 1..1500"),
    ("heat slot9 oven1 5m 1200", "no taught target 'slot9'"),
])
def test_bad_heat_lines(line, error):
    assert error in main.check_recipe_text(line)[1][0][1]


def test_heat_mission_checked_against_the_mir():
    assert "no MiR mission called 'go to oven1'" in main.check_recipe_text("heat slot1 oven1 5m 1200", ["other"])[1][0][1]
