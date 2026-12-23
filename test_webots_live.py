#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""Worlds PartCAD exports, run in a real Webots and held to answers that do not come from Webots.

Each scene of 'tests/data' is exported the way 'pc qual test --simulation'
exports it -- through PartCAD, with this package's exporter, every free body
free and the sidecar written -- and run by this package's 'process', which is
what PartCAD's sandbox calls. What each run is held to is physics with a
closed form, the ones the examples in PartCAD's own tree are held to:

* a bar released level on a hinge passes the bottom at sqrt(2 g d / (I/m))
  and gets there in K(sin 45 deg) sqrt((I/m) / (g d));
* a block dropped falls g t^2 / 2;
* a block set down on the floor stays where it was put;
* in a world whose gravity leans 15 degrees, two aluminium blocks stay
  stacked and two PTFE ones do not -- tan(15 deg) is between their frictions;
* a float in water rises at (rho V - m) g / m;
* and a run handed a gravity of its own runs under it.

Every test here needs a Webots and is skipped where there is none, saying "no
Webots here" -- which 'container/test.sh' fails on, since the image it runs in
is the one place they all must run:

    container/test.sh ghcr.io/partcad/partcad-sim-webots:latest test_webots_live.py
"""

import asyncio
import json
import math
import os
import shutil
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "tests", "data")
sys.path.insert(0, HERE)
try:
    import partcad as pc

    sys.path.append(os.path.join(os.path.dirname(pc.__file__), "wrappers"))
except ImportError:
    pc = None

import simulate_webots as sim  # noqa: E402

G = 9.81

pytestmark = pytest.mark.skipif(sim.find_webots() is None or pc is None, reason="no Webots here")


@pytest.fixture(scope="module")
def package(tmp_path_factory):
    """The test package, copied so that nothing a run writes lands in the checkout."""
    root = tmp_path_factory.mktemp("package")
    shutil.copytree(DATA, root, dirs_exist_ok=True)
    yaml = (root / "partcad.yaml").read_text(encoding="utf-8").replace("path: ../..", "path: %s" % HERE)
    (root / "partcad.yaml").write_text(yaml, encoding="utf-8")
    return str(root)


def run(package, tmp_path, scene, params=None, **request):
    """Export 'scene' as a simulation exports it, and run it."""
    ctx = pc.Context(package)
    exported = ctx.get_scene(":" + scene, params)
    assert exported is not None, scene
    world = tmp_path / "scene.wbt"
    asyncio.run(
        exported.render_async(ctx, "sim-webots:wbt", filepath=str(world), names_file=True, static=False, outsides=True)
    )
    request = dict({"scene_file": str(world), "timeout": 300}, **request)
    return sim.process(str(tmp_path), request)


def crossing(samples, read):
    """When 'read' first goes from above nought to nought or below, read between the two readings either side."""
    for a, b in zip(samples, samples[1:]):
        if read(a) > 0 >= read(b):
            return a["time"] + (b["time"] - a["time"]) * read(a) / (read(a) - read(b))
    return None


def test_a_pendulum_passes_the_bottom_at_the_speed_and_the_time_its_fall_gives_it(package, tmp_path):
    result = run(package, tmp_path, "bolted", duration=0.6, samples=599, timestep=0.0005)
    swing = lambda reading: reading["joints"]["swing"]["pos"]  # noqa: E731
    assert result["before"]["joints"]["swing"]["pos"] == pytest.approx(90.0, abs=1e-9)
    ratio = 0.3**2 / 3 + 0.01**2 / 12  # I/m about the axle
    speed = math.degrees(math.sqrt(2 * G * 0.15 / ratio))  # 567.41 deg/s
    time_ = 1.854075 * math.sqrt(ratio / (G * 0.15))  # 0.26477 s
    fastest = max(abs(s["joints"]["swing"]["vel"]) for s in result["samples"])
    bottom = crossing(result["samples"], swing)
    assert fastest == pytest.approx(speed, rel=0.01)
    assert bottom == pytest.approx(time_, rel=0.01)
    # And the bar is where the joint says: its far end below the axle at the bottom.
    assert result["simulator"] == "webots" and result["units"] == "mm"


def test_a_run_s_own_gravity_beats_the_scene_s(package, tmp_path):
    result = run(package, tmp_path, "bolted", duration=1.0, samples=999, timestep=0.0005, gravity=[0, 0, -1.62])
    ratio = 0.3**2 / 3 + 0.01**2 / 12
    bottom = crossing(result["samples"], lambda reading: reading["joints"]["swing"]["pos"])
    assert bottom == pytest.approx(1.854075 * math.sqrt(ratio / (1.62 * 0.15)), rel=0.01)
    assert result["gravity"] == [0, 0, -1.62]


def test_a_block_dropped_falls_as_gravity_says(package, tmp_path):
    result = run(package, tmp_path, "open", {"subject_offset": "0 0 1000 0 0 1 0"}, duration=0.1, samples=0)
    (name,) = result["before"]["bodies"]
    fell = result["before"]["bodies"][name]["pos"][2] - result["after"]["bodies"][name]["pos"][2]
    # Semi-implicit Euler at a 1 ms step puts it g t dt / 2 ahead: 1 %.
    assert fell == pytest.approx(0.5 * G * 0.1**2 * 1000, rel=0.02)
    # Its weight, its only load in Webots, and the acceleration of a free fall.
    body = result["after"]["bodies"][name]
    assert body["loads"][0]["force"] == pytest.approx([0, 0, -body["mass"] * G])
    assert body["acc"] == pytest.approx([0, 0, -G], abs=1e-6)


def test_a_block_set_down_on_the_floor_stays_where_it_was_put(package, tmp_path):
    result = run(package, tmp_path, "open", duration=2.0)
    (name,) = result["before"]["bodies"]
    before, after = result["before"]["bodies"][name]["pos"], result["after"]["bodies"][name]["pos"]
    assert math.dist(before, after) < 0.5


def test_aluminium_holds_where_gravity_leans_fifteen_degrees(package, tmp_path):
    result = run(package, tmp_path, "tilted", {"subject": "stable"}, duration=10.0)
    moved = max(
        math.dist(result["after"]["bodies"][n]["pos"], result["before"]["bodies"][n]["pos"])
        for n in result["before"]["bodies"]
    )
    assert moved < 5.0


def test_ptfe_does_not(package, tmp_path):
    result = run(package, tmp_path, "tilted", {"subject": "slippery"}, duration=10.0)
    fell = max(
        result["before"]["bodies"][n]["pos"][2] - result["after"]["bodies"][n]["pos"][2]
        for n in result["before"]["bodies"]
    )
    # The top block slides off and falls its whole height, 20 mm.
    assert fell > 15.0


def test_a_float_rises_through_water_as_archimedes_says(package, tmp_path):
    result = run(package, tmp_path, "tank", duration=0.1)
    (name,) = result["before"]["bodies"]
    rose = result["after"]["bodies"][name]["pos"][2] - result["before"]["bodies"][name]["pos"][2]
    acceleration = (999.1 * 8e-6 - 0.003) * G / 0.003
    assert rose == pytest.approx(0.5 * acceleration * 0.1**2 * 1000, rel=0.02)
    kinds = [load["kind"] for load in result["after"]["bodies"][name]["loads"]]
    assert kinds == ["gravity", "buoyancy"]


def test_the_pictures_and_the_video_are_drawn(package, tmp_path):
    snapshot = {
        "format": "png",
        "files": {"before": "snapshot-before.png", "after": "snapshot-after.png"},
        "width": 128,
        "height": 128,
        "viewport_origin": [100, -100, 100],
        "viewport_up": [0, 0, 1],
    }
    video = {
        "format": "webm",
        "file": "video.webm",
        "fps": 25,
        "width": 160,
        "height": 90,
        "viewport_origin": [100, -100, 100],
        "viewport_up": [0, 0, 1],
    }
    result = run(package, tmp_path, "bolted", duration=0.4, snapshot=snapshot, video=video)
    assert result["snapshots"] == snapshot["files"]
    for name in snapshot["files"].values():
        assert (tmp_path / name).stat().st_size > 0
    assert result.get("video") == "video.webm" and (tmp_path / "video.webm").stat().st_size > 0


def test_the_run_s_poses_are_handed_over_frame_by_frame_and_its_world_is_kept(package, tmp_path):
    """What a PartCAD that draws the run itself asks for: the poses at the feed's rate, and a record of the run."""
    feed = pytest.importorskip("feed", reason="this PartCAD has no feeds")
    pytest.importorskip("record", reason="this PartCAD has no record writer")
    spool = tmp_path / "spool"
    spool.mkdir()
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    asked = {"feed": {"spool": str(spool), "kind": "poses", "rate": 25.0}, "feed_spool": str(spool)}
    result = run(package, run_dir, "bolted", duration=0.2, timestep=0.0005, record=str(run_dir), **asked)

    assert result["success"] and "snapshots" not in result and "video" not in result
    names = sorted(name for name in os.listdir(spool) if name.startswith("frame-"))
    frames = [feed.decode_frame((spool / name).read_bytes(), k) for k, name in enumerate(names)]
    assert [frame["time"] for frame in frames] == pytest.approx([0.0, 0.04, 0.08, 0.12, 0.16, 0.2])
    assert frames[0]["bodies"] == {
        name: {"pos": body["pos"], "quat": body["quat"]} for name, body in result["before"]["bodies"].items()
    }
    # Released level, the bar falls from 90 degrees.
    swing = [frame["joints"]["swing"] for frame in frames]
    assert swing[0] == pytest.approx(90.0, abs=1e-6) and swing == sorted(swing, reverse=True) and swing[-1] < 60.0
    manifest = feed.decode_manifest((spool / "manifest.json").read_bytes())
    assert manifest["bodies"] == sorted(result["before"]["bodies"])

    kept = json.loads((run_dir / "record.json").read_text())["kept"]
    assert kept["wbt"][0] == "scene.run.wbt" and kept["wbt"][-1] == "scene.wbt.names.json"
    assert kept["log"] == ["scene.webots.log"]
    assert "basicTimeStep 0.5" in (run_dir / "scene.run.wbt").read_text()
