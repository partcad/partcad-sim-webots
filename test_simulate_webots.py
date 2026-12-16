#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""What the Webots run does on this side of Webots (see 'simulate_webots.py').

None of this needs a Webots. What the plugin does is hand Webots a world and
turn what its supervisor recorded into what PartCAD reads, and the places that
can be quietly wrong are all on this side:

* what a run may be asked for, refused before anything starts;
* the world it steps: its meshes found, its step and its gravity set, the
  supervisor added;
* the frame: the world's 'Pose' is turned for a leaning gravity, and every
  reading has to be turned back;
* the units, radians to degrees and metres to millimetres;
* a joint's speed, which is worked out from its two bodies' velocities, and a
  ball's and a free body's readings, which are worked out from their poses;
* and a Webots that dies, or never ends, which has to be reported as what it
  is rather than waited on.

'test_webots_live.py' is the end-to-end half, in a real Webots.
"""

import json
import math
import os
import stat
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import partcad as pc

    sys.path.append(os.path.join(os.path.dirname(pc.__file__), "wrappers"))
except ImportError:
    pass

import kinematics  # noqa: E402

import simulate_webots as sim  # noqa: E402
import webots_common  # noqa: E402

X = (1.0, 0.0, 0.0)
Y = (0.0, 1.0, 0.0)
Z = (0.0, 0.0, 1.0)


def free(kind, axis, lower=None, upper=None, value=0.0):
    return {
        "type": "free",
        "kind": kind,
        "axis": list(axis),
        "lower": lower,
        "upper": upper,
        "value": value,
        "source": [{"side": "to", "parameter": "p"}],
        "coupling": None,
    }


def joint(steps, name="j"):
    return kinematics.Joint({"name": name, "parent": "base", "child": "arm", "steps": steps})


#
# What a run may be asked for
#


def test_a_run_s_parameters_default_to_ten_seconds_at_the_world_s_step():
    assert sim.run_parameters({}, 0.001) == (10.0, 0.001, 1, 10000, 0)


@pytest.mark.parametrize(
    "request_, said",
    [
        ({"duration": 0}, "duration"),
        ({"duration": "long"}, "duration"),
        ({"timestep": -1}, "timestep"),
        ({"timestep": 2.0}, "timestep"),
        ({"timestep": 0.0003}, "whole milliseconds"),
        ({"timestep": 0.0015}, "whole milliseconds"),
        ({"samples": 2.5}, "samples"),
        ({"samples": 20000}, "samples"),
        ({"duration": 1e9, "timestep": 0.001}, "steps"),
    ],
)
def test_an_absurd_run_is_refused_naming_the_parameter(request_, said):
    with pytest.raises(ValueError, match=said):
        sim.run_parameters(request_, 0.001)


def test_a_step_that_divides_a_millisecond_is_read_every_millisecond():
    assert sim.run_parameters({"timestep": 0.0005, "duration": 0.6, "samples": 599}, 0.001) == (
        0.6,
        0.0005,
        1,
        1200,
        599,
    )
    assert sim.run_parameters({"timestep": 0.002}, 0.001)[2] == 2


def test_readings_are_the_start_evenly_spaced_samples_and_the_end():
    assert sim.schedule(1.0, 1, 0) == [0.0, 1.0]
    assert sim.schedule(1.0, 1, 3) == pytest.approx([0.0, 0.25, 0.5, 0.75, 1.0])


def test_the_budget_is_stopped_short_of_to_say_how_far_the_run_got():
    deadline, budget = sim.deadline_of({"timeout": 100}, 0.0)
    assert (deadline, budget) == (90.0, 100.0)
    assert sim.deadline_of({}, 0.0)[1] == sim.DEFAULT_TIMEOUT


#
# The world a run steps
#

WORLD = """#VRML_SIM R2027a utf8
WorldInfo {
  basicTimeStep 1.0
  gravity 9.81
}
DEF PARTCAD_WORLD Pose {
  rotation 0 0 1 0
  children [
    DEF bar Solid {
      children [ Shape { geometry Mesh { url [ "scene_meshes/bar.stl" ] } } ]
    }
  ]
}
"""


class FakeNames(sim.Names):
    def __init__(self, webots=None, bodies=None, joints=None):
        super().__init__(
            {"bodies": bodies or {}, "joints": joints or {}, "webots": webots or {"world": "PARTCAD_WORLD"}}
        )


def test_the_world_a_run_steps_finds_its_meshes_sets_its_step_and_has_a_supervisor():
    text, rotation = sim.prepare_world(WORLD, "/runs/7", FakeNames(), 0.0005, None)
    assert 'url [ "/runs/7/scene_meshes/bar.stl" ]' in text
    assert "basicTimeStep 0.5" in text
    assert 'controller "partcad_supervisor"' in text and "supervisor TRUE" in text
    assert rotation == (1.0, 0.0, 0.0, 0.0)


def test_a_gravity_the_run_is_handed_turns_the_world_again():
    text, rotation = sim.prepare_world(WORLD, "/runs/7", FakeNames(), 0.001, [0, 0, -1.62])
    assert "\n  gravity 1.62" in text
    text, rotation = sim.prepare_world(WORLD, "/runs/7", FakeNames(), 0.001, [2.539, 0, -9.476])
    axis_angle = [float(v) for v in text.split("DEF PARTCAD_WORLD Pose {\n  rotation ")[1].split("\n")[0].split()]
    assert math.degrees(axis_angle[3]) == pytest.approx(15.0, abs=0.01)
    assert webots_common.rotate(rotation, [2.539 / 9.81, 0, -9.476 / 9.81]) == pytest.approx([0, 0, -1], abs=1e-3)


def test_a_world_with_no_pose_to_turn_is_refused_when_a_gravity_is_handed():
    with pytest.raises(ValueError, match="Pose"):
        sim.prepare_world(WORLD.replace("PARTCAD_WORLD", "OTHER"), "/", FakeNames(), 0.001, [0, 0, -1])


def test_a_world_this_package_did_not_write_is_refused(tmp_path):
    world = tmp_path / "w.wbt"
    world.write_text(WORLD)
    with pytest.raises(ValueError, match="sidecar"):
        sim.read_names(str(world))


#
# Readings, from what a supervisor records
#

IDENTITY_ORIENTATION = [1, 0, 0, 0, 1, 0, 0, 0, 1]


def raw_body(p, o=None, v=None, c=None):
    return {"p": list(p), "o": list(o or IDENTITY_ORIENTATION), "v": list(v or [0.0] * 6), "c": list(c or p)}


def matrix(q):
    return [x for row in webots_common.quat_to_matrix(q) for x in row]


def hinge_names(start=0.0, axis=Y):
    j = joint([free("turn", Z, -120, 120, value=start)], name="swing")
    return FakeNames(
        bodies={
            "frame": {"path": ["frame"], "static": True, "mass": 0.17, "centerOfMass": [0, 0, 0]},
            "bar": {"path": ["bar"], "static": False, "mass": 0.162, "centerOfMass": [150, 0, 0]},
        },
        joints={
            "swing": {
                "path": ["swing"],
                "joint": "swing",
                "kind": "hinge",
                "parent": "frame",
                "child": "bar",
                "axis": list(axis),
                "map": kinematics.joint_map(j, start=False),
            }
        },
    )


def test_a_hinge_reads_webots_value_in_degrees_and_its_speed_from_its_bodies():
    names = hinge_names()
    reader = sim.Reader(names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81], loads=False)
    raw = {
        "time": 0.25,
        "bodies": {"frame": raw_body((0, 0, 0.4)), "bar": raw_body((0, 0.03, 0.4), v=[0, 0, -1.4, 0, 2.0, 0])},
        "joints": {"swing": 1.0},
    }
    reading = reader.reading(raw)
    swing = reading["joints"]["swing"]
    assert swing["type"] == "revolute"
    assert swing["pos"] == pytest.approx(math.degrees(1.0))
    # About the axis, and only about it: the angular velocity across it is
    # not the joint's.
    assert swing["vel"] == pytest.approx(math.degrees(2.0))
    assert reading["bodies"]["bar"]["pos"] == pytest.approx([0.0, 30.0, 400.0])


def test_a_reading_is_turned_back_into_the_scene_s_frame():
    """The world's Pose is turned so that a leaning gravity points down; what is read has to be turned back."""
    _magnitude, rotation = webots_common.gravity_frame([2.539, 0, -9.476])
    names = hinge_names()
    reader = sim.Reader(names, rotation, [2.539, 0, -9.476], loads=False)
    scene = [0.1, 0.2, 0.3]
    in_webots = webots_common.rotate(rotation, scene)
    orientation = matrix(rotation)
    raw = {
        "time": 0.0,
        "bodies": {"frame": raw_body(in_webots, orientation), "bar": raw_body(in_webots, orientation)},
        "joints": {"swing": 0.0},
    }
    bar = reader.reading(raw)["bodies"]["bar"]
    assert bar["pos"] == pytest.approx([100.0, 200.0, 300.0])
    assert bar["quat"] == pytest.approx([1.0, 0.0, 0.0, 0.0], abs=1e-12)


def test_a_hinge_s_axis_turns_with_its_parent():
    """The axis is in the parent's frame: a parent turned a quarter turn about Z turns the axis with it."""
    names = hinge_names(axis=X)
    reader = sim.Reader(names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81], loads=False)
    quarter = webots_common.axis_angle_to_quat(Z, math.pi / 2)
    raw = {
        "time": 0.1,
        "bodies": {
            "frame": raw_body((0, 0, 0), matrix(quarter)),
            "bar": raw_body((0, 0, 0), v=[0, 0, 0, 0.0, 3.0, 0.0]),
        },
        "joints": {"swing": 0.5},
    }
    assert reader.reading(raw)["joints"]["swing"]["vel"] == pytest.approx(math.degrees(3.0))


def test_a_slider_s_speed_is_its_child_s_along_its_axis():
    j = joint([free("move", X, 0, 500, value=200.0)], name="slide")
    names = FakeNames(
        bodies={"rail": {"path": ["rail"], "static": True}, "car": {"path": ["car"], "static": False, "mass": 0.05}},
        joints={
            "slide": {
                "path": ["slide"],
                "joint": "slide",
                "kind": "slider",
                "parent": "rail",
                "child": "car",
                "axis": [1.0, 0.0, 0.0],
                "map": kinematics.joint_map(j, start=False),
            }
        },
    )
    reader = sim.Reader(names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81], loads=False)
    raw = {
        "time": 0.2,
        "bodies": {"rail": raw_body((0, 0, 0)), "car": raw_body((0.1, 0, 0), v=[-0.98, 0, 0.5, 0, 0, 0])},
        "joints": {"slide": 0.1},
    }
    slide = reader.reading(raw)["joints"]["slide"]
    assert slide["pos"] == pytest.approx(100.0)
    assert slide["vel"] == pytest.approx(-980.0)


def test_a_ball_is_read_from_its_two_bodies_poses():
    j = joint([free("turn", X), free("turn", Y), free("turn", Z)], name="ball")
    names = FakeNames(
        bodies={"base": {"path": ["base"], "static": True}, "arm": {"path": ["arm"], "static": False}},
        joints={
            "ball": {
                "path": ["ball"],
                "joint": "ball",
                "kind": "ball",
                "parent": "base",
                "child": "arm",
                "map": kinematics.joint_map(j),
                "ball": {"in_parent": [[1, 0, 0, 0], [0, 0, 0]], "in_child": [[1, 0, 0, 0], [0, 0, 0]]},
            }
        },
    )
    reader = sim.Reader(names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81], loads=False)
    turned = webots_common.axis_angle_to_quat(X, math.radians(30))
    raw = {
        "time": 0.1,
        "bodies": {"base": raw_body((0, 0, 0)), "arm": raw_body((0, 0, 0), matrix(turned), v=[0, 0, 0, 1.0, 0, 0])},
        "joints": {},
    }
    ball = reader.reading(raw)["joints"]["ball"]
    assert ball["type"] == "ball"
    assert ball["quat"] == pytest.approx(list(turned), abs=1e-9)
    # Its three turns, about X, Y and Z in its own frame: thirty about X.
    assert sorted(abs(v) for v in ball["pos"].values()) == pytest.approx([0.0, 0.0, 30.0], abs=1e-9)
    assert ball["vel"] == pytest.approx([math.degrees(1.0), 0.0, 0.0], abs=1e-9)


def test_a_floating_joint_is_its_child_s_pose_against_its_parent():
    steps = [free("move", X), free("move", Y), free("move", Z), free("turn", X), free("turn", Y), free("turn", Z)]
    j = kinematics.Joint({"name": "loose", "parent": "base", "child": "block", "steps": steps})
    entry = {"joint": "loose", "kind": "floating", "body": "block", "map": kinematics.joint_map(j)}
    entry["map"]["parent"] = "base"
    names = FakeNames(
        bodies={"base": {"path": ["base"], "static": False}, "block": {"path": ["block"], "static": False}},
        joints={"loose": entry},
    )
    reader = sim.Reader(names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81], loads=False)
    raw = {
        "time": 0.1,
        "bodies": {
            "base": raw_body((0, 0, 0.02)),
            "block": raw_body((0, 0, 0.07), v=[0, 0, -0.981, 0, 0, 0]),
        },
        "joints": {},
    }
    loose = reader.reading(raw)["joints"]["loose"]
    assert loose["type"] == "floating"
    moves = [value for key, value in loose["pos"].items() if key != "quat"]
    assert max(moves) == pytest.approx(50.0)
    assert min(v for k, v in loose["vel"].items() if k != "angular") == pytest.approx(-981.0)


def test_loads_are_a_body_s_weight_and_its_lift_with_its_accelerations():
    names = FakeNames(
        webots={"world": "PARTCAD_WORLD", "medium": {"density": 1000.0}},
        bodies={
            "float": {
                "path": ["float"],
                "static": False,
                "mass": 0.003,
                "displacement": {"volume": 8000.0, "centerOfVolume": [0.0, 0.0, 1.0]},
            }
        },
    )
    reader = sim.Reader(names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81], loads=True)
    raw = {
        "time": 0.1,
        "bodies": {"float": raw_body((0, 0, 0.2), v=[0, 0, 1.6, 0, 0, 0])},
        "joints": {},
        "previous": {"float": [0, 0, 1.58, 0, 0, 0]},
        "previous_time": 0.099,
    }
    body = reader.reading(raw)["bodies"]["float"]
    assert body["mass"] == 0.003
    assert body["acc"] == pytest.approx([0.0, 0.0, 20.0])
    gravity, lift = body["loads"]
    assert gravity["kind"] == "gravity" and gravity["force"] == pytest.approx([0, 0, -0.003 * 9.81])
    assert lift["kind"] == "buoyancy" and lift["force"] == pytest.approx([0, 0, 1000 * 8e-6 * 9.81])
    assert lift["at"] == pytest.approx([0.0, 0.0, 201.0])


def test_the_first_reading_s_accelerations_are_read_over_the_step_after_it():
    names = FakeNames(bodies={"block": {"path": ["block"], "static": False, "mass": 0.02}})
    reader = sim.Reader(names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81], loads=True)
    raw = {"time": 0.0, "bodies": {"block": raw_body((0, 0, 1))}, "joints": {}}
    first = {"time": 0.001, "velocities": {"block": [0, 0, -0.00981, 0, 0, 0]}}
    assert reader.reading(raw, first)["bodies"]["block"]["acc"] == pytest.approx([0, 0, -9.81])


#
# Finding Webots, and running it
#


def _executable(path, text):
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    return str(path)


def test_webots_is_found_on_path_and_under_webots_home(tmp_path):
    launcher = _executable(tmp_path / "webots", "#!/bin/sh\n")
    assert sim.find_webots({"PATH": str(tmp_path)}) == launcher
    home = tmp_path / "home"
    home.mkdir()
    under_home = _executable(home / "webots", "#!/bin/sh\n")
    assert sim.find_webots({"PATH": "/nowhere", "WEBOTS_HOME": str(home)}) == under_home


def test_a_machine_with_no_webots_is_told_what_to_arrange(tmp_path, monkeypatch):
    monkeypatch.setattr(sim, "find_webots", lambda environment=None: None)
    monkeypatch.setattr(sim, "read_names", lambda scene: FakeNames())
    with pytest.raises(sim.WebotsMissing, match="docker"):
        sim.process(str(tmp_path), {"scene_file": str(tmp_path / "x.wbt")})


def test_webots_runs_in_batch_mode_on_a_port_and_an_x_server_of_its_own(tmp_path):
    xvfb = _executable(tmp_path / "xvfb-run", "#!/bin/sh\n")
    command = sim.command_of("/w/webots", "/r/worlds/scene.wbt", 4321, {"PATH": str(tmp_path)})
    if sys.platform.startswith("linux"):
        assert command[:2] == [xvfb, "-a"]
    for flag in ("--batch", "--mode=fast", "--no-rendering", "--port=4321"):
        assert flag in command
    assert command[-1] == "/r/worlds/scene.wbt"


def test_no_display_and_no_xvfb_is_said_rather_than_hung(tmp_path):
    if not sys.platform.startswith("linux"):
        pytest.skip("a display is a Linux matter")
    with pytest.raises(sim.WebotsMissing, match="xvfb"):
        sim.command_of("/w/webots", "/r/scene.wbt", 4321, {"PATH": str(tmp_path)})


def _scene(tmp_path):
    """A world and a sidecar the run accepts, for a fake Webots to be handed."""
    import naming

    world = tmp_path / "scene.wbt"
    world.write_text(WORLD)
    naming.write_sidecar(str(world), "wbt", {}, {"bar": {"path": ["bar"], "static": False}}, {})
    data = json.loads((tmp_path / "scene.wbt.names.json").read_text())
    data["webots"] = {"world": "PARTCAD_WORLD", "timestep": 0.001, "rotation": [1, 0, 0, 0]}
    (tmp_path / "scene.wbt.names.json").write_text(json.dumps(data))
    return str(world)


@pytest.mark.skipif(sys.platform.startswith("win"), reason="process groups are a POSIX matter here")
def test_a_webots_that_dies_is_reported_with_what_it_said(tmp_path, monkeypatch):
    fake = _executable(tmp_path / "webots", "#!/bin/sh\necho 'ERROR: the world is broken'\nexit 3\n")
    monkeypatch.setattr(sim, "find_webots", lambda environment=None: fake)
    monkeypatch.setattr(sim, "command_of", lambda launcher, world, port, environment: [launcher, world])
    with pytest.raises(Exception, match=r"exit status 3.*the world is broken"):
        sim.process(str(tmp_path), {"scene_file": _scene(tmp_path), "duration": 0.1})


@pytest.mark.skipif(sys.platform.startswith("win"), reason="process groups are a POSIX matter here")
def test_a_webots_that_never_ends_is_stopped_at_the_budget_with_everything_it_started(tmp_path, monkeypatch):
    marker = tmp_path / "child.pid"
    fake = _executable(
        tmp_path / "webots",
        "#!/bin/sh\nsleep 600 &\necho $! > %s\nwait\n" % marker,
    )
    monkeypatch.setattr(sim, "find_webots", lambda environment=None: fake)
    monkeypatch.setattr(sim, "command_of", lambda launcher, world, port, environment: [launcher, world])
    started = time.monotonic()
    with pytest.raises(sim.OutOfTime, match="budget"):
        sim.process(
            str(tmp_path), {"scene_file": _scene(tmp_path), "duration": 0.1, "timeout": 3, "startup_timeout": 60}
        )
    assert time.monotonic() - started < 30
    child = int(marker.read_text())
    time.sleep(0.5)
    with pytest.raises(OSError):
        os.kill(child, 0)


@pytest.mark.skipif(sys.platform.startswith("win"), reason="process groups are a POSIX matter here")
def test_a_webots_that_never_starts_the_supervisor_is_said_to_have_hung(tmp_path, monkeypatch):
    fake = _executable(tmp_path / "webots", "#!/bin/sh\necho 'loading'\nsleep 600\n")
    monkeypatch.setattr(sim, "find_webots", lambda environment=None: fake)
    monkeypatch.setattr(sim, "command_of", lambda launcher, world, port, environment: [launcher, world])
    with pytest.raises(Exception, match="hung while it loaded"):
        sim.process(
            str(tmp_path), {"scene_file": _scene(tmp_path), "duration": 0.1, "timeout": 60, "startup_timeout": 1}
        )
