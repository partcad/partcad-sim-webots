#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""The bodies, joints and world the Webots exporter writes (see 'export_wbt.py').

None of this needs a Webots: what is checked is the plan -- which Solid each
body is, which joint each joint, at what start, with what stops, and what is
refused -- against PartCAD's own 'kinematics', and the world text and sidecar
against what Webots and the run read out of them. 'test_webots_live.py' runs
what the exporter writes in a real Webots.

The trees are written by hand, in the form PartCAD hands an exporter
('partcad.joint.Joint.to_envelope'), so that every row of PartCAD's joint
table is checked without a CAD kernel; geometry is stood in for where the
world is written. The primitive recogniser is checked against real solids
where OpenCASCADE is installed, and skipped where it is not.
"""

import math
import os
import re
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import partcad as pc

    sys.path.append(os.path.join(os.path.dirname(pc.__file__), "wrappers"))
except ImportError:
    pass

import kinematics  # noqa: E402
import naming  # noqa: E402
import urdf_common  # noqa: E402

import export_wbt  # noqa: E402
import webots_common  # noqa: E402

X = (1.0, 0.0, 0.0)
Y = (0.0, 1.0, 0.0)
Z = (0.0, 0.0, 1.0)


def free(kind, axis, lower=None, upper=None, value=0.0, coupling=None):
    """One free step as the tree states it (PartCAD's 'FreeStep.to_envelope')."""
    return {
        "type": "free",
        "kind": kind,
        "axis": list(axis),
        "lower": lower,
        "upper": upper,
        "value": value,
        "source": [{"side": "to", "parameter": "p"}],
        "coupling": coupling,
    }


def fixed(translation=(0, 0, 0), axis=(0, 0, 1), angle=0, role="adjustment"):
    return {"type": "fixed", "role": role, "location": [list(translation), list(axis), angle]}


def two_bodies(steps, physics=None, record=None):
    """A base and an arm on one joint of the given steps, as PartCAD's tree states them."""
    joint = dict({"name": "j", "parent": "base", "child": "arm", "steps": steps}, **(record or {}))
    if physics:
        joint["physics"] = physics
    location = urdf_common.to_packed(kinematics.Joint(joint).location())
    return {
        "name": "pkg:rig",
        "label": "rig",
        "kind": "assembly",
        "assembly": [
            {"name": "pkg:base", "label": "base", "kind": "part", "brep": b"b"},
            {"name": "pkg:arm", "label": "arm", "kind": "part", "brep": b"a", "location": location, "joint": joint},
        ],
    }


def bolted(tree, location=None):
    """The assembly placed in a scene with its root welded to the world, as the pendulum's scene places it."""
    subject = dict(tree, label="subject", kind="assembly", fixed=True)
    if location is not None:
        subject["location"] = location
    return {"name": "//p:world", "label": "world", "kind": "scene", "assembly": [subject]}


def plan(tree, static=False, properties=None):
    return export_wbt.Planner(kinematics.bodies(tree, properties), static=static).plan()


def _close(a, b, tolerance=1e-9):
    return max(abs(float(x) - float(y)) for x, y in zip(a, b)) <= tolerance


#
# Every row of the joint table: Webots' own joint, a free body, or a refusal
#

NATIVE_ROWS = [
    ("revolute", [free("turn", Z, -90, 90)], "HingeJoint"),
    ("revolute, open", [free("turn", Z)], "HingeJoint"),
    ("prismatic", [free("move", X, 0, 50)], "SliderJoint"),
    ("ball", [free("turn", X), free("turn", Y), free("turn", Z)], "BallJoint"),
]

REFUSED_ROWS = [
    ("cylindrical", [free("turn", Z), free("move", (0, 0, -1))], kinematics.CYLINDRICAL),
    (
        "screw",
        [free("turn", Z), free("move", Z, coupling={"step": 0, "ratio": 0.5 / 360.0, "offset": 0.0})],
        kinematics.SCREW,
    ),
    ("universal", [free("turn", Z), free("turn", X)], kinematics.UNIVERSAL),
    ("planar", [free("move", X), free("move", Y), free("turn", Z)], kinematics.PLANAR),
    ("composite", [free("turn", Z), fixed((100, 0, 0)), free("turn", Z)], kinematics.COMPOSITE),
]


@pytest.mark.parametrize("label, steps, node", NATIVE_ROWS, ids=[row[0] for row in NATIVE_ROWS])
def test_every_native_joint_is_webots_own(label, steps, node):
    planned = plan(two_bodies(steps))
    (root,) = planned.roots
    (child,) = root.children
    assert child.joint.node == node
    assert planned.reported["j"]["kind"] == {"HingeJoint": "hinge", "SliderJoint": "slider", "BallJoint": "ball"}[node]


@pytest.mark.parametrize("label, steps, kind", REFUSED_ROWS, ids=[row[0] for row in REFUSED_ROWS])
def test_a_joint_webots_has_none_for_is_refused_naming_the_ways_on(label, steps, kind):
    with pytest.raises(export_wbt.Refused) as refused:
        plan(two_bodies(steps))
    assert refused.value.joints == [("j", kind)]
    message = str(refused.value)
    assert "the %s joint 'j'" % kind in message and "MuJoCo" in message and "native joints" in message


def test_every_refused_joint_is_named_at_once():
    """Two joints Webots cannot write: both in one refusal, rather than the first and then the second."""
    first = two_bodies(REFUSED_ROWS[0][1])
    second_joint = {"name": "k", "parent": "arm", "child": "lid", "steps": REFUSED_ROWS[3][1]}
    first["assembly"].append(
        {
            "name": "pkg:lid",
            "label": "lid",
            "kind": "part",
            "brep": b"l",
            "location": urdf_common.to_packed(kinematics.Joint(second_joint).location()),
            "joint": second_joint,
        }
    )
    with pytest.raises(export_wbt.Refused) as refused:
        plan(first)
    assert [name for name, _kind in refused.value.joints] == ["j", "k"]


def test_the_types_written_and_refused_are_every_type_there_is():
    written = set(export_wbt.NATIVE) | {kinematics.FLOATING}
    refused = {row[2] for row in REFUSED_ROWS}
    assert written | refused == set(kinematics.NATIVE) | {kinematics.COMPOSITE}
    assert not written & refused


#
# Where a joint starts, and what bounds it
#


def test_a_hinge_keeps_partcad_s_zero_and_starts_where_the_assembly_shows_it():
    """Webots reads the endPoint's pose as the joint's state, and 'position' as its value: PartCAD's start."""
    planned = plan(two_bodies([free("turn", Z, -120, 120, value=90.0)]))
    (root,) = planned.roots
    (child,) = root.children
    assert child.joint.position == 90.0
    assert (child.joint.lower, child.joint.upper) == (-120, 120)
    # The endPoint is where the assembly shows it, the joint at its start.
    assert _close(child.frame[1], child.body.joint.location()[1])
    entry = planned.reported["j"]
    # Webots' value is PartCAD's in radians: nothing to add back.
    assert entry["map"] == kinematics.joint_map(child.body.joint, start=False)
    assert entry["map"]["coordinates"][0]["start"] == 0.0
    assert _close(entry["axis"], child.body.joint.axis_in_parent(0))


def test_a_bound_open_on_one_side_is_a_billion_away_and_open_on_both_is_none():
    world = _world(two_bodies([free("turn", Z, None, 30, value=-90.0)]))
    assert re.search(r"minStop -1000000000\.0\s+maxStop 0\.523598775598", world)
    assert "position -1.5707963267948966" in world
    assert "minStop" not in _world(two_bodies([free("turn", Z, value=270.0)]))


def test_a_hinge_stop_webots_would_not_apply_is_written_open_and_said_to_be():
    planned = plan(two_bodies([free("turn", Z, -200, 30)]))
    (child,) = planned.roots[0].children
    assert (child.joint.lower, child.joint.upper) == (None, 30)
    assert any("half a turn" in warning and "lower" in warning for warning in planned.warnings)


def test_a_slider_s_stops_are_in_metres():
    world = _world(two_bodies([free("move", X, 0, 50, value=20.0)]))
    assert re.search(r"position 0\.02\s+minStop 0\s+maxStop 0\.05", world)


def test_a_ball_is_rezeroed_and_says_where_its_frame_is_in_each_body():
    """Webots' ball has no start: its child is written where it starts, and the map adds the start back."""
    steps = [free("turn", X, value=5.0), free("turn", Y, value=10.0), free("turn", Z, value=90.0)]
    planned = plan(two_bodies(steps))
    (child,) = planned.roots[0].children
    entry = planned.reported["j"]
    joint = child.body.joint
    assert entry["map"] == kinematics.joint_map(joint)
    assert entry["map"]["rotation"] != [1.0, 0.0, 0.0, 0.0]
    in_parent = kinematics._pose_of_data(entry["ball"]["in_parent"])
    in_child = kinematics._pose_of_data(entry["ball"]["in_child"])
    # One frame where the ball starts: the child's frame in the parent's, then
    # the ball's frame in the child's, is the ball's frame in the parent's.
    assert _close(kinematics.compose(joint.location(), in_child)[1], in_parent[1])
    assert _close(kinematics.compose(joint.location(), in_child)[0], in_parent[0])


def test_a_bounded_ball_s_cone_is_not_written_and_said_not_to_be():
    steps = [free("turn", X), free("turn", Y), free("turn", Z)]
    planned = plan(two_bodies(steps, record={"turnLimit": 20.0}))
    assert planned.roots[0].children[0].body.joint.turn_limit == 20.0
    assert any("cone" in warning and "20 deg" in warning for warning in planned.warnings)


def test_a_floating_joint_is_a_free_solid_read_against_its_parent():
    steps = [
        free("move", X),
        free("move", Y),
        free("move", Z, value=100),
        free("turn", X),
        free("turn", Y),
        free("turn", Z),
    ]
    planned = plan(two_bodies(steps))
    assert [p.body.name for p in planned.roots] == ["rig", "arm"]
    entry = planned.reported["j"]
    assert entry["kind"] == "floating" and entry["body"] == "arm" and entry["map"]["parent"] == "rig"
    # Where it starts: 100 mm up, not at its zero.
    assert _close(planned.roots[1].frame[1], (0.0, 0.0, 100.0), 1e-6)


#
# What moves and what does not
#


def test_a_body_welded_to_the_world_has_no_physics_and_its_joints_still_move():
    planned = plan(bolted(two_bodies([free("turn", Z, -90, 90)])))
    (root,) = planned.roots
    assert not root.dynamic
    assert root.children[0].dynamic


def test_static_welds_every_free_root_and_a_simulation_frees_it():
    tree = two_bodies([free("turn", Z, -90, 90)])
    assert not plan(tree, static=True).roots[0].dynamic
    assert plan(tree, static=False).roots[0].dynamic


#
# Gravity
#


def test_a_gravity_that_points_down_turns_nothing():
    magnitude, rotation = webots_common.gravity_frame([0, 0, -9.81])
    assert magnitude == pytest.approx(9.81) and rotation == (1.0, 0.0, 0.0, 0.0)
    assert webots_common.gravity_frame(None) == (9.81, (1.0, 0.0, 0.0, 0.0))


@pytest.mark.parametrize("gravity", [[2.539, 0, -9.476], [0, 0, 9.81], [1, 2, 3], [0, -9.81, 0]])
def test_a_leaning_gravity_is_the_world_turned_so_that_it_points_down(gravity):
    magnitude, rotation = webots_common.gravity_frame(gravity)
    assert magnitude == pytest.approx(math.sqrt(sum(v * v for v in gravity)))
    down = webots_common.rotate(rotation, [v / magnitude for v in gravity])
    assert _close(down, (0.0, 0.0, -1.0), 1e-12)


def test_the_tilted_scene_is_fifteen_degrees_about_y():
    _magnitude, rotation = webots_common.gravity_frame([2.539, 0, -9.476])
    axis, angle = webots_common.quat_to_axis_angle(rotation)[:3], webots_common.quat_to_axis_angle(rotation)[3]
    assert math.degrees(angle) == pytest.approx(15.0, abs=0.01)
    assert _close(axis, (0.0, -1.0, 0.0), 1e-9) or _close(axis, (0.0, 1.0, 0.0), 1e-9)


#
# Names
#


@pytest.mark.parametrize(
    "name, written", [("bar", "bar"), ("leg-2", "leg_2"), ("2nd", "2nd_2"), ("a b", "a_b"), ("TRUE", "TRUE_2")]
)
def test_a_def_is_partcad_s_name_where_vrml_can_hold_it(name, written):
    names = naming.Transcoder(webots_common.wbt_names(), "_")
    got = names.claim(name, "body")
    assert webots_common.wbt_names().valid(got)
    if webots_common.wbt_names().valid(name):
        assert got == name
    else:
        assert got != name


def test_what_this_package_names_yields_to_a_body_of_the_same_name():
    tree = {
        "name": "//p:world",
        "label": "world",
        "kind": "scene",
        "assembly": [{"name": "pkg:x", "label": "PARTCAD_WORLD", "kind": "part", "brep": b"x"}],
    }
    world = _world(tree, ground_plane=True)
    assert "DEF PARTCAD_WORLD Solid" in world
    assert re.search(r"DEF PARTCAD_WORLD_\d+ Pose", world)


#
# The world and the sidecar, with geometry stood in for
#


@pytest.fixture(autouse=True)
def stand_in_geometry(monkeypatch, tmp_path):
    """Every part a 20 mm box at its origin, and every mesh an empty file: no CAD kernel."""
    import ocp_serialize

    monkeypatch.setattr(
        export_wbt, "node_geometry", lambda node: "shape" if ocp_serialize.is_shape_object(node) else None
    )
    monkeypatch.setattr(export_wbt, "write_mesh", lambda shape, path, options: open(path, "wb").close())
    monkeypatch.setattr(
        export_wbt,
        "primitive_of",
        lambda shape: {"kind": "box", "size": [20.0, 20.0, 20.0], "pose": ((1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0))},
    )
    monkeypatch.setattr(ocp_serialize, "is_shape_object", lambda node: isinstance(node, dict) and "brep" in node)
    monkeypatch.setattr(ocp_serialize, "is_assembly_object", lambda node: isinstance(node, dict) and "assembly" in node)


def cube(mass, mu=None):
    moment = mass * 0.02**2 / 6.0
    physics = {
        "mass": mass,
        "volume": 8000.0,
        "centerOfMass": [0.0, 0.0, 0.0],
        "centerOfVolume": [0.0, 0.0, 0.0],
        "inertia": {"ixx": moment, "iyy": moment, "izz": moment, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0},
    }
    if mu is not None:
        physics["friction"] = mu
    return physics


def weighed(tree, mass=0.0216, frictions=None):
    index = {}

    def walk(node):
        if "brep" in node:
            label = node.get("label")
            index[node["name"]] = {"physics": cube(mass, (frictions or {}).get(label))}
        for child in node.get("assembly") or []:
            walk(child)

    walk(tree)
    return index


def _export(tmp_path, tree, **request):
    path = tmp_path / "scene.wbt"
    request.setdefault("properties", weighed(tree))
    request.setdefault("static", False)
    result = export_wbt.process(str(path), dict({"shape_tree": tree}, **request))
    return result, path


def _world(tree, **request):
    import tempfile

    with tempfile.TemporaryDirectory() as directory:
        import pathlib

        _result, path = _export(pathlib.Path(directory), tree, **request)
        return path.read_text(encoding="utf-8")


def stack(lower="pkg:block", upper="pkg:block", fixed_floor=False):
    return {
        "name": "//p:world",
        "label": "world",
        "kind": "scene",
        "assembly": [
            {"name": lower, "label": "bottom", "kind": "part", "brep": b"b", "location": [[0, 0, 10], [0, 0, 1], 0]},
            {"name": upper, "label": "top", "kind": "part", "brep": b"t", "location": [[0, 0, 30], [0, 0, 1], 0]},
        ],
    }


def test_the_world_states_its_release_a_millisecond_step_and_no_auto_disable(tmp_path):
    world = _world(stack())
    assert world.startswith("#VRML_SIM R2027a utf8\n")
    assert "basicTimeStep 1.0" in world
    assert "physicsDisableTime 0" in world
    assert 'coordinateSystem "ENU"' in world


def test_every_pair_of_materials_is_written_at_the_larger_coefficient_with_no_bounce(tmp_path):
    tree = stack("pkg:al", "pkg:ptfe")
    world = _world(tree, properties=weighed(tree, frictions={"bottom": 1.05, "top": 0.04}))
    pairs = {
        (m.group(1), m.group(2)): float(m.group(3))
        for m in re.finditer(r'material1 "([^"]+)" material2 "([^"]+)" coulombFriction \[ ([^ ]+) \] bounce 0', world)
    }
    assert pairs[("partcad_ground", "partcad_mu_0.04")] == 1.0
    assert pairs[("partcad_ground", "partcad_mu_1.05")] == 1.05
    assert pairs[("partcad_mu_0.04", "partcad_mu_0.04")] == 0.04
    assert pairs[("partcad_mu_0.04", "partcad_mu_1.05")] == 1.05
    assert pairs[("partcad_mu_1.05", "partcad_mu_1.05")] == 1.05
    assert "bounce 0.5" not in world


def test_a_body_that_states_no_friction_is_given_one(tmp_path):
    world = _world(stack())
    assert 'contactMaterial "partcad_mu_1.0"' in world


def test_a_box_is_collided_as_webots_box_in_metres(tmp_path):
    world = _world(stack())
    assert "geometry Box { size 0.02 0.02 0.02 }" in world
    assert "geometry Mesh" in world  # what it looks like


def test_two_mesh_bodies_are_said_to_collide_badly(tmp_path, monkeypatch):
    monkeypatch.setattr(export_wbt, "primitive_of", lambda shape: None)
    result, _path = _export(tmp_path, stack())
    assert any("triangle meshes" in warning for warning in result["warnings"])


def test_physics_is_the_body_s_mass_centre_and_inertia_in_si(tmp_path):
    world = _world(stack())
    assert "mass 0.0216" in world
    assert "centerOfMass [ 0 0 0 ]" in world
    assert "inertiaMatrix [ 1.44e-06 1.44e-06 1.44e-06, 0 0 0 ]" in world


def test_a_leaning_gravity_turns_the_world_s_pose(tmp_path):
    world = _world(stack(), properties=weighed(stack()), static=False, world={"gravity": [2.539, 0, -9.476]})
    rotation = re.search(r"DEF PARTCAD_WORLD Pose \{\s*rotation ([^\n]+)", world).group(1).split()
    assert math.degrees(float(rotation[3])) == pytest.approx(15.0, abs=0.01)
    assert re.search(r"\n  gravity 9\.81", world)


def test_a_medium_is_a_fluid_filling_the_world_that_drags_nothing(tmp_path):
    result, path = _export(
        tmp_path,
        stack(),
        world={"medium": {"material": "//p:water", "density": 999.1, "viscosity": 0.001138}},
        names_file=True,
    )
    world = path.read_text(encoding="utf-8")
    # At the top of the world: Webots takes no Fluid inside a Pose.
    assert re.search(r"\nFluid \{\n  name \"partcad_medium\"\n  density 999\.1", world)
    assert world.count('ImmersionProperties { fluidName "partcad_medium" }') == 2
    assert "dragForceCoefficients" not in world
    assert any("drags none" in warning for warning in result["warnings"])
    sidecar = naming.read_sidecar(str(path))
    assert sidecar["webots"]["medium"]["density"] == 999.1
    assert sidecar["bodies"]["top"]["displacement"]["volume"] == 8000.0


def test_the_sidecar_says_what_a_run_needs(tmp_path):
    tree = bolted(two_bodies([free("turn", Z, -120, 120, value=90.0)]), location=[[0, 0, 400], [0, 0, 1], 0])
    result, path = _export(tmp_path, tree, names_file=True)
    assert os.path.basename(naming.sidecar_path(str(path))) in result["files"]
    sidecar = naming.read_sidecar(str(path))
    assert sidecar["format"] == "wbt"
    subject, arm = sidecar["bodies"]["subject"], sidecar["bodies"]["arm"]
    assert subject["static"] is True and arm["static"] is False
    assert arm["mass"] == 0.0216 and subject["mass"] == 0.0216
    assert arm["shapes"][0]["primitive"]["kind"] == "box"
    joint = sidecar["joints"]["j"]
    assert (joint["kind"], joint["parent"], joint["child"], joint["path"]) == ("hinge", "subject", "arm", ["j"])
    assert sidecar["webots"]["world"] == "PARTCAD_WORLD" and sidecar["webots"]["ground"] == "PARTCAD_GROUND"


def test_a_file_exported_to_open_has_no_sidecar(tmp_path):
    _result, path = _export(tmp_path, stack(), names_file=True)
    assert naming.read_sidecar(str(path)) is not None
    _result, path = _export(tmp_path, stack())
    assert naming.read_sidecar(str(path)) is None


def test_the_world_parses_as_nodes_of_balanced_braces_and_brackets(tmp_path):
    world = _world(bolted(two_bodies([free("turn", X), free("turn", Y), free("turn", Z)])))
    text = re.sub(r'"[^"]*"', '""', world)
    assert text.count("{") == text.count("}") and text.count("[") == text.count("]")


#
# What a mesh is written as, and what a primitive is
#


def test_a_mesh_is_scaled_to_metres(tmp_path):
    import struct

    path = tmp_path / "t.stl"
    with open(path, "wb") as f:
        f.write(b"\0" * 80 + struct.pack("<I", 1))
        f.write(struct.pack("<3f", 0, 0, 1) + struct.pack("<9f", 10, 0, 0, 0, 20, 0, 0, 0, 30) + b"\0\0")
    export_wbt.scale_stl(str(path), 0.001)
    data = path.read_bytes()
    assert struct.unpack_from("<3f", data, 84) == (0.0, 0.0, 1.0)
    assert struct.unpack_from("<9f", data, 96) == pytest.approx((0.01, 0, 0, 0, 0.02, 0, 0, 0, 0.03))


def _ocp():
    try:
        import OCP  # noqa: F401

        return True
    except ImportError:
        return False


@pytest.mark.skipif(not _ocp(), reason="no OpenCASCADE here")
def test_a_solid_that_is_a_box_a_sphere_or_a_cylinder_is_recognised_and_no_other(monkeypatch):
    monkeypatch.undo()
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeSphere
    from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

    box = BRepPrimAPI_MakeBox(gp_Pnt(-5, -10, 0), 10, 20, 30).Shape()
    found = export_wbt.primitive_of(box)
    assert found["kind"] == "box" and found["size"] == pytest.approx([10, 20, 30])
    assert found["pose"][1] == pytest.approx((0, 0, 15))

    sphere = BRepPrimAPI_MakeSphere(gp_Pnt(1, 2, 3), 7).Shape()
    found = export_wbt.primitive_of(sphere)
    assert found["kind"] == "sphere" and found["radius"] == pytest.approx(7)

    cylinder = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), 4, 50).Shape()
    found = export_wbt.primitive_of(cylinder)
    assert found["kind"] == "cylinder" and found["radius"] == pytest.approx(4) and found["height"] == pytest.approx(50)
    # Webots' cylinder is along its Z: turned onto X.
    assert _close(webots_common.rotate(found["pose"][0], (0, 0, 1)), (1, 0, 0), 1e-9)
    assert found["pose"][1] == pytest.approx((25, 0, 0))

    holed = BRepAlgoAPI_Cut(
        box, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), 2, 40).Shape()
    ).Shape()
    assert export_wbt.primitive_of(holed) is None
