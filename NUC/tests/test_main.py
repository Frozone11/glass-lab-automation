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
    save("targets", {"oven1": {"tag": 1}, "slot1": {"tag": None}})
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
        return lambda *a, **k: self.calls.append((self.name, attr) + tuple(x for x in a if isinstance(x, str)))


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
