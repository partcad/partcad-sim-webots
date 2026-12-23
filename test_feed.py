#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""The poses feed a Webots run hands a PartCAD that draws the run itself, and what it keeps for an export.

None of this needs a Webots. A fake one plays the supervisor's part
('partcad_supervisor.Stream' and its answer): it reads the plan it is handed,
streams a frame a line at the plan's rate while it "runs", and answers. What is
checked is this side of it: each line becomes a frame of PartCAD's feed while
the run is still going, under PartCAD's names, in the scene's frame and in
millimetres, the manifest first; a line written halfway waits for its end; and
asked for a record, the run keeps the world as Webots ran it beside the one
exported, with its meshes, its sidecar and what Webots wrote. The supervisor's
stream itself is run against a stand-in for Webots' controller library.

'test_webots_live.py' runs the same against a real Webots.
"""

import importlib.util
import json
import os
import stat
import sys
import types

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import partcad as pc

    sys.path.append(os.path.join(os.path.dirname(pc.__file__), "wrappers"))
except ImportError:
    pass

import simulate_webots as sim  # noqa: E402

WORLD = """#VRML_SIM R2027a utf8
WorldInfo {
  basicTimeStep 1.0
  gravity 9.81
}
DEF PARTCAD_WORLD Pose {
  rotation 0 0 1 0
  children [
    DEF block Solid {
      children [ Shape { geometry Mesh { url [ "scene_meshes/block.stl" ] } } ]
    }
  ]
}
"""

# A Webots that plays the supervisor: it reads the plan beside the controller
# it was given, streams a frame a line at the plan's rate -- the block falling
# from 0.11 m as g t^2 / 2 says, the last line written in two halves -- says it
# started, prints what Webots would, and answers with two readings.
FAKE = r"""#!%(python)s
import json, os, sys, time
world = sys.argv[1]
scratch = os.path.dirname(os.path.dirname(world))
with open(os.path.join(scratch, "controllers", "partcad_supervisor", "plan.json")) as f:
    plan = json.load(f)
print("WARNING: System below the minimal requirements.", flush=True)
open(plan["output"] + ".started", "w").close()

def state(t):
    return {"block": {"p": [0.0, 0.0, 0.11 - 0.5 * 9.81 * t * t], "o": [1, 0, 0, 0, 1, 0, 0, 0, 1]}}

if plan.get("stream"):
    rate, count = float(plan["stream_rate"]), 0
    with open(plan["stream"], "a") as stream:
        for step in range(int(round(plan["duration"] / 0.001)) + 1):
            t = step * 0.001
            if t < count / rate - 1e-9:
                continue
            line = json.dumps({"time": t, "bodies": state(t), "joints": {}}) + "\n"
            if t >= plan["duration"] - 1e-9:
                stream.write(line[:10])
                stream.flush()
                time.sleep(0.3)
                line = line[10:]
            stream.write(line)
            stream.flush()
            count += 1
            time.sleep(0.02)

def reading(t, full=True):
    said = state(t)
    for entry in said.values():
        entry.update({"v": [0.0, 0.0, -9.81 * t, 0.0, 0.0, 0.0], "c": entry["p"]})
    return {"time": t, "bodies": said, "joints": {}}

end = plan["duration"]
answer = {"status": "done", "readings": [reading(0.0), reading(end)], "frames": [], "time": end}
with open(plan["output"] + ".partial", "w") as f:
    json.dump(answer, f)
os.replace(plan["output"] + ".partial", plan["output"])
"""


def _scene(tmp_path):
    """A world, its mesh and a sidecar the run accepts, as the exporter leaves them in a run's directory."""
    import naming

    world = tmp_path / "scene.wbt"
    world.write_text(WORLD)
    (tmp_path / "scene_meshes").mkdir()
    (tmp_path / "scene_meshes" / "block.stl").write_bytes(b"solid block\nendsolid block\n")
    naming.write_sidecar(str(world), "wbt", {}, {"subject": {"path": ["block"], "static": False}}, {})
    data = json.loads((tmp_path / "scene.wbt.names.json").read_text())
    data["webots"] = {"world": "PARTCAD_WORLD", "timestep": 0.001, "rotation": [1, 0, 0, 0], "ground": "GROUND"}
    (tmp_path / "scene.wbt.names.json").write_text(json.dumps(data))
    return str(world)


@pytest.fixture
def fake_webots(tmp_path, monkeypatch):
    if sys.platform.startswith("win"):
        pytest.skip("the fake Webots is a POSIX script")
    path = tmp_path / "bin" / "webots"
    path.parent.mkdir()
    path.write_text(FAKE % {"python": sys.executable})
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setattr(sim, "find_webots", lambda environment=None: str(path))
    monkeypatch.setattr(sim, "command_of", lambda launcher, world, port, environment: [launcher, world])
    monkeypatch.setattr(sim, "webots_version", lambda launcher: "R2027a")
    return str(path)


def _asked(tmp_path, rate=25.0):
    spool = tmp_path / "spool"
    spool.mkdir()
    return {"feed": {"spool": str(spool), "kind": "poses", "rate": rate}, "feed_spool": str(spool)}, spool


def test_the_stream_becomes_partcad_s_feed_while_the_run_goes(tmp_path, fake_webots, monkeypatch):
    feed = pytest.importorskip("feed", reason="this PartCAD has no feeds")
    run = tmp_path / "run"
    run.mkdir()
    asked, spool = _asked(tmp_path)
    landed = []
    take = sim.PosesFeed.take

    def watched(self):
        take(self)
        landed.append(len([name for name in os.listdir(spool) if name.startswith("frame-")]))

    monkeypatch.setattr(sim.PosesFeed, "take", watched)
    result = sim.process(str(run), dict(asked, scene_file=_scene(run), duration=0.2, loads=False))

    assert result["success"] and "snapshots" not in result and "video" not in result
    names = sorted(os.listdir(spool))
    assert names == ["frame-%08d.json" % k for k in range(6)] + ["manifest.json"]
    frames = [feed.decode_frame((spool / name).read_bytes(), k) for k, name in enumerate(names[:-1])]
    assert [frame["time"] for frame in frames] == pytest.approx([0.0, 0.04, 0.08, 0.12, 0.16, 0.2])
    # Under PartCAD's name, in millimetres, falling g t^2 / 2 from 110 mm.
    assert [frame["bodies"]["subject"]["pos"][2] for frame in frames] == pytest.approx(
        [110.0 - 0.5 * 9.81 * t * t * 1000.0 for t in (0.0, 0.04, 0.08, 0.12, 0.16, 0.2)]
    )
    assert frames[0]["bodies"]["subject"] == {
        "pos": result["before"]["bodies"]["subject"]["pos"],
        "quat": result["before"]["bodies"]["subject"]["quat"],
    }
    # Frames landed while Webots was still running, not all at the end.
    assert any(0 < count < 6 for count in landed)
    manifest = feed.decode_manifest((spool / "manifest.json").read_bytes())
    assert manifest["bodies"] == ["subject"] and [item["kind"] for item in manifest["added"]] == ["plane", "light"]
    assert manifest["timestep"] == 0.001 and manifest["duration"] == 0.2
    assert not any("feed" in warning for warning in result.get("warnings") or [])


def test_a_run_asked_for_no_feed_streams_nothing(tmp_path, fake_webots):
    run = tmp_path / "run"
    run.mkdir()
    spool = tmp_path / "spool"
    spool.mkdir()
    result = sim.process(str(run), {"scene_file": _scene(run), "duration": 0.1, "loads": False})
    assert result["success"] and os.listdir(spool) == []


def test_a_run_keeps_the_world_as_it_ran_and_what_webots_wrote(tmp_path, fake_webots):
    pytest.importorskip("record", reason="this PartCAD has no record writer")
    run = tmp_path / "run"
    run.mkdir()
    scene = _scene(run)
    result = sim.process(
        str(run),
        {
            "scene_file": scene,
            "duration": 0.1,
            "loads": False,
            "timestep": 0.0005,
            "gravity": [0, 0, -1.62],
            "record": str(run),
        },
    )
    assert result["success"]

    # The run's directory is the record; only the run's world and its log were written into it.
    kept = json.loads((run / "record.json").read_text())["kept"]
    assert kept == {
        "wbt": ["scene.run.wbt", "scene_meshes/block.stl", "scene.wbt.names.json"],
        "log": ["scene.webots.log"],
    }
    ran = (run / "scene.run.wbt").read_text()
    # The step and the gravity the run used; its meshes where the world exported names them; no supervisor.
    assert "basicTimeStep 0.5" in ran and "\n  gravity 1.62" in ran
    assert 'url [ "scene_meshes/block.stl" ]' in ran and "supervisor" not in ran
    # The world exported is as the exporter wrote it.
    assert (run / "scene.wbt").read_text() == WORLD
    assert "System below the minimal requirements" in (run / "scene.webots.log").read_text()


def test_a_run_asked_for_no_record_keeps_nothing(tmp_path, fake_webots):
    run = tmp_path / "run"
    run.mkdir()
    sim.process(str(run), {"scene_file": _scene(run), "duration": 0.1, "loads": False})
    assert sorted(os.listdir(run)) == ["scene.wbt", "scene.wbt.names.json", "scene_meshes"]


def test_a_line_written_halfway_waits_for_its_end(tmp_path):
    feed = pytest.importorskip("feed", reason="this PartCAD has no feeds")
    pytest.importorskip("kinematics", reason="PartCAD's sandbox helpers ('wrappers') are not installed")
    asked, spool = _asked(tmp_path)
    stream = tmp_path / "frames.jsonl"
    names = sim.Names({"bodies": {"subject": {"path": ["block"]}}, "joints": {}, "webots": {"world": "W"}})
    poses = sim.PosesFeed(sim.feed_producer(asked), str(stream), names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81])
    line = json.dumps({"time": 0.0, "bodies": {"block": {"p": [0, 0, 0.1], "o": [1, 0, 0, 0, 1, 0, 0, 0, 1]}}}) + "\n"
    stream.write_text(line[:20])
    poses.take()
    assert not any(name.startswith("frame-") for name in os.listdir(spool))
    with open(stream, "a") as f:
        f.write(line[20:])
    poses.take()
    (frame,) = [feed.decode_frame((spool / n).read_bytes()) for n in os.listdir(spool) if n.startswith("frame-")]
    assert frame["bodies"]["subject"]["pos"] == pytest.approx([0.0, 0.0, 100.0])


def test_a_stream_that_is_not_one_stops_the_feed_and_says_why(tmp_path):
    pytest.importorskip("feed", reason="this PartCAD has no feeds")
    pytest.importorskip("kinematics", reason="PartCAD's sandbox helpers ('wrappers') are not installed")
    asked, _spool = _asked(tmp_path)
    stream = tmp_path / "frames.jsonl"
    names = sim.Names({"bodies": {"subject": {"path": ["block"]}}, "joints": {}, "webots": {"world": "W"}})
    for written in ("not json\n", '{"time": 0.0}\n', '{"time": 0.0, "bodies": {"block": {"p": [0, 0]}}}\n'):
        stream.write_text(written)
        poses = sim.PosesFeed(sim.feed_producer(asked), str(stream), names, (1.0, 0.0, 0.0, 0.0), [0, 0, -9.81])
        poses.take()
        assert poses.problem.startswith("the supervisor streamed a frame that is not one"), written
        # And says so once: what is streamed after it is not read.
        poses.take()


def test_the_supervisor_streams_a_frame_at_each_instant_of_the_rate(tmp_path, monkeypatch):
    """The first step at or past each k / rate, once; a step past two instants writes one, and the next the next."""
    # Loaded under a name of its own, against a stand-in for Webots' library,
    # and put nowhere another test would import it from.
    monkeypatch.setitem(sys.modules, "controller", types.SimpleNamespace(Supervisor=object))
    spec = importlib.util.spec_from_file_location("supervisor_under_test", os.path.join(HERE, "partcad_supervisor.py"))
    partcad_supervisor = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(partcad_supervisor)

    path = tmp_path / "frames.jsonl"
    stream = partcad_supervisor.Stream(str(path), 25.0)
    for step in range(0, 101, 30):
        t = step / 1000.0
        stream.write(t, lambda full: {"block": {"p": [0, 0, t]}}, lambda: {"swing": t})
    stream.close()
    lines = [json.loads(line) for line in path.read_text().splitlines()]
    assert [line["time"] for line in lines] == [0.0, 0.06, 0.09]
    assert lines[1]["bodies"] == {"block": {"p": [0, 0, 0.06]}} and lines[1]["joints"] == {"swing": 0.06}
    # Asked for no stream, it writes nothing and stops nothing.
    quiet = partcad_supervisor.Stream(None, 25.0)
    quiet.write(0.0, lambda full: {}, lambda: {})
    quiet.close()


def test_the_declaration_says_it_feeds_and_what_it_keeps():
    with open(os.path.join(HERE, "partcad.yaml"), encoding="utf-8") as f:
        declared = yaml.safe_load(f)
    simulation = declared["simulation"]["webots"]
    assert simulation["feed"] == "poses"
    assert list(simulation["keeps"]) == ["wbt", "log"]
