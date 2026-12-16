#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""The Webots world exporter (declared under 'export:' in partcad.yaml beside this).

Writes a PartCAD scene -- or an assembly, or any other shape -- as a Webots
``.wbt`` world plus the mesh files it references, from the assembly *tree*
PartCAD hands every exporter as ``request["shape_tree"]``: every node's name,
label and placement is data here, which the geometry the tree decodes to would
not keep.

**Which nodes are bodies** is not decided here. It is PartCAD's body rule,
'kinematics.bodies()' (sections 7 and 8.8 of PartCAD's simulation design
record), the one copy the MJCF, SDFormat and URDF exporters write too:

  * every body is one Webots ``Solid``, named and found by its DEF: a body
    nothing holds -- an element of a scene, the root of an assembly, the child
    of a floating joint -- at the top of the world, at its pose; a body a joint
    holds as that joint's ``endPoint``, inside the Solid of the body it hangs
    from, where the assembly shows it;
  * every part welded into a body is a ``Shape`` of its Solid at its place in
    the body, and a ``boundingObject`` it collides as (see 'Collision'); the
    Solid's ``Physics`` is the body's mass, centre of mass and inertia as
    PartCAD combined them;
  * a body welded to the world -- a scene element marked ``fixed: true`` -- is a
    Solid with no ``Physics``, which is how Webots says "this does not move":
    a joint to it is a joint to the world, so a pendulum bolted down swings.

**Joints**, by what 'kinematics.classify()' says each one is (section 8.13.4):

  * a ``revolute`` is Webots' ``HingeJoint``, a ``prismatic`` its
    ``SliderJoint`` and a ``ball`` its ``BallJoint``;
  * a ``floating`` joint holds nothing: its child is a Solid of its own at the
    top of the world, where it starts, read against the body it was connected
    to;
  * a ``cylindrical``, ``screw``, ``planar`` or ``composite`` joint has no Webots
    joint, and neither does a ``universal`` one this package can stand behind
    (Webots' ``Hinge2Joint`` will not join a body welded to the world, and is
    not written for that reason); the export **refuses** each ('Refused'),
    naming every one at once and the ways on, rather than writing links of a
    mass nobody measured.

**Where a joint starts.** Webots states it, which SDFormat does not: a
joint's ``position`` is its value as the world is loaded, and its ``endPoint``
is written where that value puts it -- Webots reads the Solid's pose as the
joint's state at load, and ``position`` as what that state is called. So a
hinge and a slider keep PartCAD's zero, as an MJCF hinge does with its
``ref``: ``position`` is the ``toParams`` start, ``minStop`` and ``maxStop``
are PartCAD's bounds as they are, and the joint map says the engine's value
is PartCAD's in metres and radians. A ``BallJoint`` has no such field, so a
ball is re-zeroed ('kinematics.rezeroed()', section 8.13.5): its child written
where it starts, the map saying how to add the start back.

**Gravity.** Webots' gravity is a magnitude along the world's down axis, and a
scene's may lean. So everything -- the ground included -- is written inside one
``Pose`` (DEF 'PARTCAD_WORLD') turned so that the scene's gravity points down
Webots' -Z ('webots_common.gravity_frame'); nothing moves relative to anything
else, and the simulation turns every reading back into the scene's frame. The
rotation is the identity for a scene whose gravity points down.

**The fluid** a scene is filled with is a Webots 'Fluid' filling the world, which lifts every body by what
it displaces and drags none: see 'MEDIUM_NAME'.

**Friction** is a fact about a pair of materials in Webots (a
``ContactProperties`` of ``WorldInfo``), not about one body, and Webots' own
pair is a coefficient of one that *bounces* half way back. So every body is
given a contact material named after its coefficient -- the ``friction`` its
parts state, or one where they state none -- and every pair of them, and of
each with the ground, is written out: at the larger of the two coefficients,
MuJoCo's rule, and with no bounce, since PartCAD states no restitution.

**Collision.** Webots collides with ODE, and ODE collides one triangle mesh
with another badly: two 20 mm cubes written as meshes and stacked fly apart in
half a second. So a part whose solid *is* a box, a sphere or a cylinder is
collided as Webots' own primitive of exactly its size, which ODE collides
well with everything; every other part collides as its triangle mesh, which
ODE collides well with the ground and with primitives and badly with another
mesh -- and the export says which bodies those are.

**Names.** Every DEF is PartCAD's name wherever a DEF can be that
('WBT_NAMES'), and transcoded otherwise; bodies and joints share one
namespace, since a DEF is unique in the world. With ``names_file: true`` --
what the simulation asks for -- '<file>.names.json' beside the world says which
DEF each body and joint became, which parts each body is welded from, each
joint's map back into PartCAD's terms ('kinematics.joint_map()'), and what the
simulation needs to read it: each body's mass, each joint's axis and its two
bodies, and what each body looks like, for the pictures.

**Units** convert at the boundary: millimetres and degrees in, metres and
radians out. Meshes are written in **metres**, because Webots' ``Mesh`` has no
scale; a shape used more than once is written once.
"""

import math
import os

# Pinned before anything that may pull OCP - see the note in ocp_serialize.
import pyexpat  # noqa: F401
import struct
import sys

sys.path.append(os.path.dirname(__file__))
import kinematics  # noqa: E402
import naming  # noqa: E402
import ocp_serialize  # noqa: E402
import urdf_common  # noqa: E402

import webots_common  # noqa: E402

# What this implementation reports for what it produces (see 'partcad.code_version'):
# raise it with any change that changes what it writes.
CACHE_VERSION = 1

MM_PER_M = webots_common.MM_PER_M
TURN = kinematics.TURN
MOVE = kinematics.MOVE
IDENTITY = kinematics.IDENTITY

# The Webots joint each kind 'kinematics.classify()' finds is written as.
NATIVE = {
    kinematics.REVOLUTE: "HingeJoint",
    kinematics.PRISMATIC: "SliderJoint",
    kinematics.BALL: "BallJoint",
}

# How far away a side of a bound a joint leaves open is written: Webots' stops
# have two sides, both or neither, and 'minStop' equal to 'maxStop' means
# neither. A billion radians or metres is a side no run reaches. A hinge's stop
# beyond half a turn either way is one ODE does not apply at all (Webots says
# "'minStop' must be greater than -pi to be effective"), so a hinge's bound of
# 180 degrees or more is not written, and is reported.
OPEN = 1e9
HINGE_STOP_LIMIT = 180.0

# PartCAD joint physics -> what Webots' joint parameters call it. Per unit of
# the joint's own motion in SI already, as PartCAD states them: written as
# they are.
JOINT_PHYSICS = {"damping": "dampingConstant", "friction": "staticFriction", "springStiffness": "springConstant"}
# What a ball's parameters take: its damping, spring and friction are uniform
# about every line through its centre, which is what each means for a ball.
SPRING_REFERENCE = "springReference"
JOINT_STATED = frozenset(JOINT_PHYSICS) | {SPRING_REFERENCE}

# How the fluid a scene is filled with is written, and what of it is not.
#
# Webots' own construct: a 'Fluid' node -- a bounded volume with a density and
# a viscosity -- and 'immersionProperties' on each Solid that names it. Webots
# lifts a Solid by the weight of the fluid its bounding object displaces, at the
# centroid of what it displaces -- Archimedes, worked out from the bounding
# object itself, a mesh as much as a box: a 20 mm cube of 3 g in fresh water
# rises 82.45 mm in 0.1 s at a 1 ms step, which is (rho V - m) g / m t^2 / 2
# and the step's own g t dt / 2. The volume is a cube two kilometres a side
# about the scene's origin, so the fluid fills the world as MuJoCo's does: there
# is no surface, and a body lighter than the fluid rises for as long as the run
# lasts.
#
# What it does not do is drag. Webots' drag is per Solid, from coefficients
# ('dragForceCoefficients', 'viscousResistanceForceCoefficient' ...) a scene does
# not state and PartCAD has no property for, so they are written as nought: a
# body is lifted and never slowed, and a ballasted float that rights itself
# rocks on rather than settling. The export says so.
MEDIUM_NAME = "partcad_medium"
MEDIUM_SIZE = 2000.0
MEDIUM_NO_DRAG = (
    "the scene is filled with %s: Webots lifts each body by what its bounding object displaces, and drags none -- "
    "its drag is per body, from coefficients a scene does not state -- so a body in it is lifted and never slowed"
)


class Refused(ValueError):
    """The joints Webots has no joint for, which the export will not write as something they are not."""

    def __init__(self, joints):
        self.joints = list(joints)
        super().__init__(refusal(self.joints))


def refusal(joints) -> str:
    """Why a world of these joints is not written, and what to do instead (section 8.13.4 of the design record)."""
    named = ", ".join("the %s joint '%s'" % (kind, name) for name, kind in joints)
    return (
        "Webots cannot simulate %s: the joints a Webots world has are a hinge, a slider and a ball (and a "
        "Hinge2Joint, which will not join a body welded to the world, and so is not written for a universal "
        "joint), and the only way to write another is through links of a mass nobody measured, which this export "
        "does not invent. Either simulate the mechanism in MuJoCo (partcad-sim-mujoco), which writes every type, "
        "or in Gazebo (partcad-sim-gazebo), which writes a screw and a universal joint; or model the body the "
        "joint stands for - for a cylindrical pair a sleeve and its carriage, for a planar joint the carriage its "
        "moves slide, for a universal joint its cross, for a composite the carriage or the ring between its "
        "freedoms - and join it by native joints" % named
    )


#
# Geometry
#

KEY_SHAPE = "shape"


def node_geometry(node):
    """The node's own shape as a live TopoDS_Shape, in its own frame, or None (see 'export_world' in sim-gazebo)."""
    if not ocp_serialize.is_shape_object(node):
        return None
    if node.get(KEY_SHAPE) is not None:
        return node[KEY_SHAPE]
    without_placement = {key: value for key, value in node.items() if key != ocp_serialize.KEY_LOCATION}
    return ocp_serialize.decode_shape(without_placement)


# How close a solid's volume has to be to a primitive's of its size for it to
# be collided as that primitive: a part in ten million. A box with a hole, a
# chamfer or a fillet is not a box, and is collided as its mesh.
PRIMITIVE_TOLERANCE = 1e-7


def primitive_of(shape):
    """What 'shape' is if it is exactly a box, a sphere or a cylinder, in its own frame (mm); otherwise None.

    One of::

        {"kind": "box", "size": [x, y, z], "pose": ((w, x, y, z), centre)}
        {"kind": "sphere", "radius": r, "pose": ...}
        {"kind": "cylinder", "radius": r, "height": h, "pose": ...}  # its axis along the pose's Z

    A box is recognised only where its faces are square to the shape's own
    axes; one turned inside its own frame is collided as its mesh, which is
    the same shape, less well collided.
    """
    from OCP.Bnd import Bnd_Box
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepGProp import BRepGProp
    from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Sphere
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    solids = 0
    explorer = TopExp_Explorer(shape, TopAbs_SOLID)
    while explorer.More():
        solids += 1
        explorer.Next()
    if solids != 1:
        return None
    faces = []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        faces.append(BRepAdaptor_Surface(TopoDS.Face_s(explorer.Current())))
        explorer.Next()
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    volume = abs(props.Mass())
    if volume <= 0:
        return None
    types = [face.GetType() for face in faces]

    def close(expected):
        return expected > 0 and abs(volume - expected) <= PRIMITIVE_TOLERANCE * expected

    if len(faces) == 6 and all(kind == GeomAbs_Plane for kind in types):
        box = Bnd_Box()
        BRepBndLib.AddOptimal_s(shape, box, False, False)
        xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
        size = [xmax - xmin, ymax - ymin, zmax - zmin]
        if close(size[0] * size[1] * size[2]):
            centre = ((xmin + xmax) / 2.0, (ymin + ymax) / 2.0, (zmin + zmax) / 2.0)
            return {"kind": "box", "size": size, "pose": ((1.0, 0.0, 0.0, 0.0), centre)}
        return None
    if len(faces) == 1 and types[0] == GeomAbs_Sphere:
        sphere = faces[0].Sphere()
        radius = sphere.Radius()
        if close(4.0 / 3.0 * math.pi * radius**3):
            location = sphere.Location()
            return {
                "kind": "sphere",
                "radius": radius,
                "pose": ((1.0, 0.0, 0.0, 0.0), (location.X(), location.Y(), location.Z())),
            }
        return None
    if len(faces) == 3 and types.count(GeomAbs_Plane) == 2 and types.count(GeomAbs_Cylinder) == 1:
        cylinder = next(face for face in faces if face.GetType() == GeomAbs_Cylinder).Cylinder()
        radius = cylinder.Radius()
        direction = cylinder.Axis().Direction()
        axis = (direction.X(), direction.Y(), direction.Z())
        for face in faces:
            if face.GetType() == GeomAbs_Plane:
                normal = face.Plane().Axis().Direction()
                if abs(abs(normal.X() * axis[0] + normal.Y() * axis[1] + normal.Z() * axis[2]) - 1.0) > 1e-9:
                    return None
        height = volume / (math.pi * radius * radius)
        centre = props.CentreOfMass()
        return {
            "kind": "cylinder",
            "radius": radius,
            "height": height,
            "pose": (_turn_z_onto(axis), (centre.X(), centre.Y(), centre.Z())),
        }
    return None


def _turn_z_onto(axis):
    """The smallest rotation (w, x, y, z) turning +Z onto 'axis': where a Webots Cylinder, along its Z, goes."""
    x, y, z = (float(v) for v in axis)
    norm = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / norm, y / norm, z / norm
    if z > 1.0 - 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    if z < -1.0 + 1e-12:
        return (0.0, 1.0, 0.0, 0.0)
    # (0, 0, 1) x axis, normalised, and the angle between them.
    cross = (-y, x, 0.0)
    return webots_common.axis_angle_to_quat(cross, math.acos(max(-1.0, min(1.0, z))))


def write_mesh(shape, path, options):
    """Triangulate 'shape' (mm) and write it out as a binary STL file in metres.

    Triangulated in millimetres, so that the tolerances PartCAD states mean
    what they say, and scaled on the way out: a Webots 'Mesh' has no scale, so
    what it reads is what the file holds.
    """
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.StlAPI import StlAPI_Writer

    BRepMesh_IncrementalMesh(
        shape,
        theLinDeflection=options["tolerance"],
        isRelative=True,
        theAngDeflection=options["angularTolerance"],
        isInParallel=True,
    )
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    if not writer.Write(shape, path) or not os.path.exists(path) or os.path.getsize(path) == 0:
        raise Exception("Failed to write the mesh file: %s" % path)
    scale_stl(path, 1.0 / MM_PER_M)


def scale_stl(path, factor):
    """Scale every vertex of a binary STL file in place."""
    with open(path, "rb") as f:
        data = bytearray(f.read())
    if len(data) < 84:
        raise Exception("Not a binary STL file: %s" % path)
    count = struct.unpack_from("<I", data, 80)[0]
    if 84 + 50 * count != len(data):
        raise Exception("Not a binary STL file: %s" % path)
    for index in range(count):
        offset = 84 + 50 * index + 12
        vertices = struct.unpack_from("<9f", data, offset)
        struct.pack_into("<9f", data, offset, *(v * factor for v in vertices))
    with open(path, "wb") as f:
        f.write(bytes(data))


#
# What PartCAD says about each part
#


def physics_of(node, properties):
    """What PartCAD says about the physics of the object behind one node (see 'kinematics.properties_of')."""
    return (kinematics.properties_of(properties, node) or {}).get("physics") or {}


def color_of(node, properties):
    """A part's colour as (r, g, b) in 0..1, or None."""
    entry = kinematics.properties_of(properties, node) or {}
    text = str(entry.get("color") or "").strip().lstrip("#")
    if len(text) not in (6, 8):
        return None
    try:
        return tuple(int(text[index : index + 2], 16) / 255.0 for index in range(0, 6, 2))
    except ValueError:
        return None


def inertia_matrix(physics):
    """'(Ixx, Iyy, Izz, Ixy, Ixz, Iyz)' about the centre of mass in the body's own axes, kg*m^2, or None.

    The tensor's own entries, as PartCAD states them and as Webots (ODE) takes
    them. A tensor stated in a frame of its own ('inertiaOrientation', roll,
    pitch and yaw in degrees) is turned into the body's.
    """
    inertia = physics.get("inertia")
    if not isinstance(inertia, dict) or not inertia:
        return None
    tensor = [
        [inertia.get("ixx", 0.0), inertia.get("ixy", 0.0), inertia.get("ixz", 0.0)],
        [inertia.get("ixy", 0.0), inertia.get("iyy", 0.0), inertia.get("iyz", 0.0)],
        [inertia.get("ixz", 0.0), inertia.get("iyz", 0.0), inertia.get("izz", 0.0)],
    ]
    tensor = [[float(v) for v in row] for row in tensor]
    orientation = physics.get("inertiaOrientation")
    if orientation:
        q = urdf_common.rpy_to_quat([math.radians(float(v)) for v in orientation])
        r = webots_common.quat_to_matrix(q)
        rotated = [[sum(r[i][k] * tensor[k][m] for k in range(3)) for m in range(3)] for i in range(3)]
        tensor = [[sum(rotated[i][k] * r[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    return (tensor[0][0], tensor[1][1], tensor[2][2], tensor[0][1], tensor[0][2], tensor[1][2])


#
# The plan: bodies and joints as plain data
#


def _pose_data(pose):
    """A pose as plain data for the sidecar: '[[w, x, y, z], [x, y, z]]', millimetres."""
    return [[float(v) for v in pose[0]], [float(v) for v in pose[1]]]


class BodyPlan:
    """One Webots Solid: one body.

    'frame' is where it is in the Solid it is written inside -- the world's
    'Pose' for one at the top, its parent body's Solid for a joint's endPoint
    -- where the assembly shows it. 'dynamic' is whether it has a 'Physics'.
    """

    def __init__(self, name, body, frame, dynamic):
        self.name = name
        self.body = body
        self.frame = frame
        self.dynamic = dynamic
        self.joint = None
        self.children = []

    def __repr__(self):
        return "<BodyPlan %s%s>" % (self.name, "" if self.dynamic else " (static)")


class JointPlan:
    """One Webots joint: its node type, its parameters in PartCAD's units, and the body it holds."""

    def __init__(self, name, node, source, child):
        self.name = name
        self.node = node
        self.source = source
        self.child = child
        # The axis of a hinge or a slider, a unit vector in the parent body's
        # frame, and the point a hinge or a ball turns about, in mm there.
        self.axis = None
        self.anchor = None
        # A hinge's or a slider's start (PartCAD's units) and its two stops,
        # None for an open side -- written as 'OPEN' away where the other side
        # is bounded, and not at all where neither is.
        self.position = 0.0
        self.lower = None
        self.upper = None
        # Webots joint parameter -> value, SI.
        self.physics = {}

    def __repr__(self):
        return "<JointPlan %s %s>" % (self.name, self.node)


class Planner:
    """The Solids and joints of a world for the bodies 'kinematics.bodies()' found.

    Plain data, and nothing written: 'write_world' turns it into a world, and
    the tests check it against the joints it came from. 'plan' raises
    'Refused', naming every joint Webots has no joint for at once, before
    anything is written.
    """

    def __init__(self, found, names=None, static=True, warnings=None):
        self.found = found
        self.names = names if names is not None else naming.Transcoder(webots_common.wbt_names(), "_")
        self.static = static
        self.warnings = warnings if warnings is not None else []
        self.unsupported = set()
        # The Solids at the top of the world, each with what hangs off it.
        self.roots = []
        self.refused = []
        # id(body) -> its BodyPlan.
        self._placed = {}
        # The name a run reports each joint by -> its sidecar entry.
        self.reported = {}
        self._prefixed = []

    def claim(self, name, kind):
        """The DEF of a PartCAD body or joint: its name where a DEF can be that, mended otherwise."""
        preferred = webots_common.def_preferred(name)
        internal = self.names.claim(name, kind, preferred=preferred)
        if preferred is not None and (kind, name) not in self._prefixed:
            self._prefixed.append((kind, name))
            self.warnings.append(
                "A Webots DEF may not begin with a digit, so the %s '%s' is written as '%s'" % (kind, name, internal)
            )
        return internal

    def written(self):
        """The bodies this writes: every one with something in it or under it."""
        return [body for body in self.found if body.parts or body.children]

    def plan(self):
        for body in self.written():
            self.claim(body.name, "body")
        for body in self.found:
            if not body.parts and not body.children:
                if body.joint is not None:
                    self.warnings.append(
                        "'%s' holds no geometry, so its joint '%s' is not written" % (body.name, body.joint.name)
                    )
                continue
            if body.is_root:
                self.root(body)
            elif id(body.parent) in self._placed:
                self.jointed(body)
        if self.refused:
            raise Refused(self.refused)
        return self

    def root(self, body):
        """A Solid at the top of the world, for a body nothing holds -- at its start, for a floating child."""
        fixed = body.parent == kinematics.WORLD
        plan = BodyPlan(self.claim(body.name, "body"), body, body.world, not fixed and not self.static)
        self.roots.append(plan)
        self._placed[id(body)] = plan
        if body.is_floating:
            self.free(body, plan)

    def free(self, body, plan):
        """The child of a floating joint: a Solid of its own ('root'), and what a run reads its joint by.

        No joint is written -- a Solid at the top of the world with a 'Physics'
        is Webots' free body -- so the joint is in the sidecar alone: its map
        ('kinematics.joint_map') says which body its pose is read against.
        """
        joint = body.joint
        name = joint.name or "%s-%s" % (body.name, body.joint_parent.name)
        self.reported[name] = {
            "joint": joint.name,
            "kind": "floating",
            "body": body.name,
            "map": kinematics.joint_map(joint),
        }
        if any(freedom.limited for freedom in joint.freedoms):
            self.warnings.append(
                "The floating joint '%s' bounds its freedoms, and a free body has no bounds: not written" % name
            )
        stated = sorted(set(joint.physics))
        if stated:
            self.warnings.append(
                "The floating joint '%s' holds nothing, so there is nothing to state its %s on: not written"
                % (name, ", ".join(stated))
            )
        if joint.mimic:
            self.warnings.append("The joint '%s' mimics another, and is written as a free body: not written" % name)

    def jointed(self, body):
        """The joint of 'body' to its parent, and its Solid as that joint's endPoint -- or a refusal."""
        parent = self._placed[id(body.parent)]
        joint = body.joint
        name = joint.name or "%s-%s" % (body.name, body.parent.name)
        kind = joint.kind
        # Where the assembly shows the body, in its parent's frame: its joint
        # at its start, which is where Webots reads the joint's state from.
        child = BodyPlan(self.claim(body.name, "body"), body, joint.location(), not self.static_child(parent))
        self._placed[id(body)] = child
        if kind not in NATIVE:
            # Planned all the same, so that what hangs off it is planned too and
            # every refusal is named at once.
            self.refused.append((name, kind))
            return
        plan = JointPlan(self.claim(name, "joint"), NATIVE[kind], joint, child)
        child.joint = plan
        parent.children.append(child)
        self.unsupported.update("joint %s" % key for key in set(joint.physics) - JOINT_STATED)
        if joint.soft_limits:
            self.unsupported.add("joint softLimits")
        if joint.mimic:
            self.warnings.append("The joint '%s' mimics another, and Webots has no mimic: not written" % name)
        for key, parameter in JOINT_PHYSICS.items():
            value = _number(joint.physics.get(key))
            if value is not None:
                plan.physics[parameter] = value
        entry = {"path": [plan.name], "joint": joint.name, "parent": body.parent.name, "child": body.name}
        if kind == kinematics.BALL:
            self.ball(plan, joint, name, entry)
        else:
            (freedom,) = joint.freedoms
            plan.axis = tuple(joint.axis_in_parent(0))
            plan.anchor = tuple(joint.anchor_in_parent(0))
            plan.position = float(freedom.value or 0.0)
            plan.lower, plan.upper = freedom.lower, freedom.upper
            if kind == kinematics.REVOLUTE:
                self._hinge_stops(plan, name)
                entry["kind"] = "hinge"
            else:
                entry["kind"] = "slider"
            reference = _number(joint.physics.get(SPRING_REFERENCE))
            if reference and "springConstant" in plan.physics:
                self.warnings.append(
                    "The joint '%s' states a spring about %g, and a Webots spring pulls towards the joint's zero: "
                    "its reference is not written" % (name, reference)
                )
            entry["axis"] = list(plan.axis)
            # Webots' zero is PartCAD's: 'position' is the start, and the
            # engine's value is PartCAD's in radians or metres.
            entry["map"] = kinematics.joint_map(joint, start=False)
        self.reported[name] = entry

    def static_child(self, parent):
        """Whether a body a joint holds is written with no 'Physics': never -- only a root is welded."""
        return False

    def ball(self, plan, joint, name, entry):
        """A ball, re-zeroed at its start: its child where it starts, and its rotation read from the two poses.

        A 'BallJoint' states no starting value, so Webots' zero of it is
        wherever its child is written, and the child is written where it
        starts ('kinematics.rezeroed()', section 8.13.5): the joint map's
        'rotation' is the start, which a reading puts back in front of what
        Webots turned it by. Recorded beside the map: the ball's frame in each
        of its two bodies, which are one frame where it starts and are what a
        run turns their poses into the ball's rotation by.
        """
        shifted = kinematics.rezeroed(joint)
        plan.anchor = tuple(shifted.origin[1])
        entry["kind"] = "ball"
        entry["map"] = kinematics.joint_map(joint)
        entry["ball"] = {
            "in_parent": _pose_data(shifted.origin),
            "in_child": _pose_data(kinematics.compose(kinematics.inverse(joint.location()), shifted.origin)),
        }
        if joint.turn_limit is not None:
            self.warnings.append(
                "The ball '%s' is bounded at %g deg from its zero, and a Webots BallJoint bounds each of three "
                "axes, which is a box and not that cone: not written" % (name, joint.turn_limit)
            )
        reference = _number(joint.physics.get(SPRING_REFERENCE))
        if reference:
            self.warnings.append(
                "The ball '%s' states a spring reference, which a ball has none of: not written" % name
            )

    def _hinge_stops(self, plan, name):
        dropped = [
            side
            for side, value in (("lower", plan.lower), ("upper", plan.upper))
            if value is not None and abs(value) >= HINGE_STOP_LIMIT
        ]
        for side in dropped:
            setattr(plan, side, None)
        if dropped:
            self.warnings.append(
                "The joint '%s' is bounded at %s degrees, and Webots applies no hinge stop at half a turn or more "
                "either way: the %s side is written open"
                % (name, "/".join("%g" % v for v in self._bounds(plan.source)), " and ".join(dropped))
            )

    @staticmethod
    def _bounds(joint):
        (freedom,) = joint.freedoms
        return [v for v in (freedom.lower, freedom.upper) if v is not None]

    def bodies(self):
        """Every BodyPlan, parents before children."""
        out = []

        def walk(plan):
            out.append(plan)
            for child in plan.children:
                walk(child)

        for plan in self.roots:
            walk(plan)
        return out


def _number(value):
    """'value' as a finite number, or None."""
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


#
# Writing it
#


class Writer:
    """The text of a world, indented as Webots writes one."""

    def __init__(self):
        self.lines = []
        self.depth = 0

    def line(self, text=""):
        self.lines.append(("  " * self.depth + text) if text else "")

    def open(self, text):
        self.line(text + " {")
        self.depth += 1

    def close(self, suffix=""):
        self.depth -= 1
        self.line("}" + suffix)

    def text(self):
        return "\n".join(self.lines) + "\n"


def _string(text):
    return '"%s"' % str(text).replace("\\", "\\\\").replace('"', '\\"')


def body_shapes(plan, state):
    """What each part of a body is, for the world and for the sidecar: its mesh, its primitive, its colour.

    Each '{"part", "mesh", "primitive", "pose", "color"}', 'pose' the part's
    placement in the body's frame and 'primitive' what 'primitive_of' found,
    or None for a part collided as its mesh.
    """
    shapes = []
    for part in plan.body.parts:
        shape = node_geometry(part.node)
        if shape is None:
            continue
        key = part.node.get(ocp_serialize.KEY_BREP)
        cached = state["meshes"].get(key)
        if cached is None:
            mesh_name = state["mesh_names"].derive(part.label or plan.name, "mesh")
            mesh_file = "%s/%s.stl" % (state["mesh_dir_name"], mesh_name)
            write_mesh(shape, os.path.join(state["mesh_dir"], "%s.stl" % mesh_name), state["options"])
            primitive = primitive_of(shape) if state["options"]["primitives"] else None
            cached = (mesh_file, primitive)
            state["meshes"][key] = cached
        mesh_file, primitive = cached
        shapes.append(
            {
                "part": part,
                "mesh": mesh_file,
                "primitive": primitive,
                "pose": part.placement,
                "color": color_of(part.node, state["properties"]),
            }
        )
    return shapes


def body_friction(plan, state):
    """The friction coefficient a body's contact material is written at, and whether its parts stated one."""
    values = sorted(
        {
            float(value)
            for part in plan.body.parts
            for value in [physics_of(part.node, state["properties"]).get("friction")]
            if _number(value) is not None
        }
    )
    if not values:
        return webots_common.DEFAULT_FRICTION, False
    if len(values) > 1:
        state["warnings"].append(
            "The parts of '%s' state the frictions %s, and Webots states one for each body: written as %g, the "
            "largest" % (plan.body.name, ", ".join("%g" % v for v in values), values[-1])
        )
    return values[-1], True


def material_name(coefficient):
    return "partcad_mu_%s" % webots_common.number(coefficient)


def write_pose(writer, pose, skip_identity=True):
    q, t = pose
    t = webots_common.metres(t)
    if not (skip_identity and all(abs(v) < 1e-15 for v in t)):
        writer.line("translation %s" % webots_common.numbers(t))
    axis_angle = webots_common.quat_to_axis_angle(q)
    if not (skip_identity and abs(axis_angle[3]) < 1e-15):
        writer.line("rotation %s" % webots_common.numbers(axis_angle))


def write_geometry(writer, shape, url_of, primitive=True):
    """One geometry node: the part's primitive where it is one and 'primitive' asks, else its mesh."""
    found = shape["primitive"] if primitive else None
    if found is None:
        writer.line("geometry Mesh { url [ %s ] }" % _string(url_of(shape["mesh"])))
    elif found["kind"] == "box":
        writer.line("geometry Box { size %s }" % webots_common.numbers(webots_common.metres(found["size"])))
    elif found["kind"] == "sphere":
        writer.line("geometry Sphere { radius %s subdivision 3 }" % webots_common.number(found["radius"] / MM_PER_M))
    else:
        writer.line(
            "geometry Cylinder { height %s radius %s subdivision 36 }"
            % (webots_common.number(found["height"] / MM_PER_M), webots_common.number(found["radius"] / MM_PER_M))
        )


def write_solid(writer, plan, state, prefix=""):
    """One Solid and everything it holds: its shapes, its joints, its bounding object and its physics."""
    writer.open("%sDEF %s Solid" % (prefix, plan.name))
    write_pose(writer, plan.frame)
    shapes = body_shapes(plan, state)
    state["shapes"][plan.body.name] = shapes
    writer.line("children [")
    writer.depth += 1
    for shape in shapes:
        writer.open("Pose")
        write_pose(writer, shape["pose"])
        writer.line("children [")
        writer.depth += 1
        writer.open("Shape")
        color = shape["color"] or (0.62, 0.66, 0.72)
        writer.line(
            "appearance PBRAppearance { baseColor %s roughness 0.6 metalness 0 }" % webots_common.numbers(color)
        )
        write_geometry(writer, shape, state["url_of"], primitive=False)
        writer.close()
        writer.depth -= 1
        writer.line("]")
        writer.close()
    for child in plan.children:
        write_joint(writer, child, state)
    writer.depth -= 1
    writer.line("]")
    writer.line("name %s" % _string(plan.name))
    coefficient, _ = body_friction(plan, state)
    state["frictions"].add(coefficient)
    state["body_materials"][plan.body.name] = coefficient
    writer.line("contactMaterial %s" % _string(material_name(coefficient)))
    if shapes:
        write_bounding(writer, plan, shapes, state)
    if plan.dynamic and state.get("medium") and shapes:
        writer.line("immersionProperties [ ImmersionProperties { fluidName %s } ]" % _string(MEDIUM_NAME))
    if plan.dynamic:
        write_physics(writer, plan, state)
    else:
        # Not written -- a Solid with no 'Physics' is one Webots does not move
        # -- and still the body's: what its weight, in a reading, is.
        physics = plan.body.physics or {}
        state["masses"][plan.body.name] = _number(physics.get("mass"))
        state["centres"][plan.body.name] = [float(v) for v in physics.get("centerOfMass") or (0.0, 0.0, 0.0)]
    writer.close()


def write_bounding(writer, plan, shapes, state):
    """The Solid's 'boundingObject': each part's primitive where it is one, else its mesh, at its place."""
    meshes = [shape for shape in shapes if shape["primitive"] is None]
    if meshes and plan.dynamic:
        state["mesh_bodies"].append(plan.body.name)
    if len(shapes) == 1 and _is_identity(shapes[0]["pose"]) and shapes[0]["primitive"] is None:
        writer.open("boundingObject Shape")
        write_geometry(writer, shapes[0], state["url_of"])
        writer.close()
        return
    writer.open("boundingObject Group")
    writer.line("children [")
    writer.depth += 1
    for shape in shapes:
        pose = shape["pose"]
        if shape["primitive"] is not None:
            pose = kinematics.compose(pose, shape["primitive"]["pose"])
        writer.open("Pose")
        write_pose(writer, pose)
        writer.line("children [")
        writer.depth += 1
        writer.open("Shape")
        write_geometry(writer, shape, state["url_of"])
        writer.close()
        writer.depth -= 1
        writer.line("]")
        writer.close()
    writer.depth -= 1
    writer.line("]")
    writer.close()


def _is_identity(pose):
    q, t = pose
    return all(abs(v) < 1e-12 for v in t) and abs(abs(q[0]) - 1.0) < 1e-12


def write_physics(writer, plan, state):
    """The Solid's 'Physics': the body's mass, centre of mass and inertia, or a density where it has none."""
    physics = plan.body.physics or {}
    mass = _number(physics.get("mass"))
    writer.open("physics Physics")
    if mass is None or mass <= 0:
        density = _number(state["density"]) or 2700.0
        writer.line("density %s" % webots_common.number(density))
        state["warnings"].append(
            "'%s' has no mass PartCAD could work out -- a mesh with no solid in it -- so Webots weighs its bounding "
            "object at %g kg/m^3, the export's 'density'" % (plan.body.name, density)
        )
        state["masses"][plan.body.name] = None
        writer.close()
        return
    writer.line("density -1")
    writer.line("mass %s" % webots_common.number(mass))
    centre = [float(v) for v in physics.get("centerOfMass") or (0.0, 0.0, 0.0)]
    writer.line("centerOfMass [ %s ]" % webots_common.numbers(webots_common.metres(centre)))
    tensor = inertia_matrix(physics)
    if tensor is not None:
        writer.line("inertiaMatrix [ %s, %s ]" % (webots_common.numbers(tensor[:3]), webots_common.numbers(tensor[3:])))
    state["masses"][plan.body.name] = mass
    state["centres"][plan.body.name] = centre
    writer.close()


def write_joint(writer, child, state):
    """One joint and the Solid it holds, as its 'endPoint'."""
    plan = child.joint
    writer.open("DEF %s %s" % (plan.name, plan.node))
    kind = plan.source.kind
    if kind == kinematics.BALL:
        writer.open("jointParameters BallJointParameters")
        writer.line("anchor %s" % webots_common.numbers(webots_common.metres(plan.anchor)))
    else:
        writer.open(
            "jointParameters %s" % ("HingeJointParameters" if kind == kinematics.REVOLUTE else "JointParameters")
        )
        writer.line("axis %s" % webots_common.numbers(plan.axis))
        if kind == kinematics.REVOLUTE:
            writer.line("anchor %s" % webots_common.numbers(webots_common.metres(plan.anchor)))
        factor = kinematics.per_si(TURN if kind == kinematics.REVOLUTE else MOVE)
        writer.line("position %s" % webots_common.number(plan.position / factor))
        if plan.lower is not None or plan.upper is not None:
            lower = -OPEN if plan.lower is None else plan.lower / factor
            upper = OPEN if plan.upper is None else plan.upper / factor
            writer.line("minStop %s" % webots_common.number(lower))
            writer.line("maxStop %s" % webots_common.number(upper))
    for parameter, value in sorted(plan.physics.items()):
        writer.line("%s %s" % (parameter, webots_common.number(value)))
    writer.close()
    write_solid(writer, child, state, prefix="endPoint ")
    writer.close()


def write_world(planner, request, path, state):
    """The world's text: its WorldInfo, a light, the ground and every Solid, inside the world's 'Pose'."""
    names = planner.names
    world_def = names.derive(webots_common.WORLD_DEF, "world")
    ground_def = names.derive(webots_common.GROUND_DEF, "ground")
    state["world_def"], state["ground_def"] = world_def, ground_def
    magnitude, rotation = webots_common.gravity_frame(state["gravity"])
    state["rotation"] = rotation

    body = Writer()
    body.open("DEF %s Pose" % world_def)
    body.line("rotation %s" % webots_common.rotation_text(rotation))
    body.line("children [")
    body.depth += 1
    if state["options"]["ground_plane"]:
        body.open("DEF %s Solid" % ground_def)
        body.line("children [")
        body.depth += 1
        body.open("Shape")
        body.line("appearance PBRAppearance { baseColor 0.84 0.85 0.87 roughness 1 metalness 0 }")
        body.line("geometry Plane { size 100 100 }")
        body.close()
        body.depth -= 1
        body.line("]")
        body.line('name "ground"')
        body.line("contactMaterial %s" % _string(webots_common.GROUND_MATERIAL))
        body.line("boundingObject Plane { size 100 100 }")
        body.line("locked TRUE")
        body.close()
    for plan in planner.roots:
        write_solid(body, plan, state)
    body.depth -= 1
    body.line("]")
    body.close()

    head = Writer()
    head.line(webots_common.HEADER)
    head.open("WorldInfo")
    head.line("info [ %s ]" % _string("Written by PartCAD from %s" % (request.get("shape_name") or "a scene")))
    head.line("basicTimeStep %s" % webots_common.number(state["timestep"] * 1000.0))
    head.line("gravity %s" % webots_common.number(magnitude))
    # Webots disables a body that has moved less than a centimetre a second for
    # a second, and freezes it there: a block creeping down a slope steeper
    # than its friction holds stops after 2.5 mm of the 22.5 mm it slides in
    # three seconds. Nought turns that off.
    head.line("physicsDisableTime 0")
    head.line('coordinateSystem "ENU"')
    head.line("contactProperties [")
    head.depth += 1
    coefficients = sorted(state["frictions"])
    materials = [(webots_common.GROUND_MATERIAL, webots_common.GROUND_FRICTION)] + [
        (material_name(c), c) for c in coefficients
    ]
    for index, (first, mu1) in enumerate(materials):
        for second, mu2 in materials[index:]:
            if first == webots_common.GROUND_MATERIAL and second == webots_common.GROUND_MATERIAL:
                continue
            head.line(
                "ContactProperties { material1 %s material2 %s coulombFriction [ %s ] bounce 0 }"
                % (_string(first), _string(second), webots_common.number(max(mu1, mu2)))
            )
    head.depth -= 1
    head.line("]")
    head.close()
    head.line("Viewpoint { %s }" % viewpoint(planner, state))
    head.line("Background { skyColor [ 0.9 0.92 0.95 ] }")
    head.line("DirectionalLight { direction -0.5 0.1 -0.9 intensity 1.5 castShadows FALSE }")
    medium = state.get("medium")
    if medium:
        # At the top of the world: Webots takes no 'Fluid' inside a 'Pose'. A
        # cube two kilometres a side about the origin holds the scene whichever
        # way the world's 'Pose' turns it.
        head.open("Fluid")
        head.line("name %s" % _string(MEDIUM_NAME))
        head.line("density %s" % webots_common.number(medium["density"]))
        head.line("viscosity %s" % webots_common.number(medium.get("viscosity") or 0.0))
        size = webots_common.number(MEDIUM_SIZE)
        head.line("boundingObject Box { size %s %s %s }" % (size, size, size))
        head.line("locked TRUE")
        head.close()
    return head.text() + body.text()


def viewpoint(planner, state):
    """A Viewpoint looking at the bodies from the front, above and to the side: for a file somebody opens."""
    points = [webots_common.metres(plan.body.world[1]) for plan in planner.bodies()]
    if not points:
        points = [[0.0, 0.0, 0.0]]
    centre = [sum(p[i] for p in points) / len(points) for i in range(3)]
    spread = max([max(abs(p[i] - centre[i]) for p in points) for i in range(3)] + [0.1])
    distance = 4.0 * spread
    position = [centre[0] - distance, centre[1] - distance, centre[2] + distance]
    # A Webots camera looks along its own +X, its +Z up: turn +X onto the
    # direction to the centre, about Z first and then down.
    look = [c - p for c, p in zip(centre, position)]
    yaw = math.atan2(look[1], look[0])
    pitch = math.atan2(-look[2], math.hypot(look[0], look[1]))
    q = webots_common.quat_mul(
        webots_common.axis_angle_to_quat((0, 0, 1), yaw), webots_common.axis_angle_to_quat((0, 1, 0), pitch)
    )
    return "orientation %s position %s" % (webots_common.rotation_text(q), webots_common.numbers(position))


def gravity_of(request, world):
    """The scene's gravity to write, in m/s^2, or None to leave Webots' own (9.81 down)."""
    if request.get("gravity") is not None:
        return webots_common.gravity_vector(request["gravity"], "the export's 'gravity'")
    if (world or {}).get("gravity") is not None:
        return webots_common.gravity_vector(world["gravity"], "the scene's 'gravity'")
    return None


def tree_of(request):
    tree = request.get("shape_tree")
    return tree if tree is not None else request.get("wrapped")


def process(path, request):
    root = tree_of(request)
    if not isinstance(root, dict) or not (
        ocp_serialize.is_shape_object(root) or ocp_serialize.is_assembly_object(root)
    ):
        raise ValueError("The Webots exporter needs a shape or an assembly to export")

    world_dir = os.path.dirname(os.path.abspath(path)) or "."
    stem = os.path.splitext(os.path.basename(path))[0] or "world"
    mesh_dir_name = request.get("mesh_dir") or "%s_meshes" % stem
    mesh_dir = os.path.join(world_dir, mesh_dir_name)

    warnings = []
    properties = request.get("properties") or {}
    world = request.get("world") or {}
    found = kinematics.bodies(root, properties)
    warnings.extend(found.problems)
    for retired in ("flatten",):
        if request.get(retired) is not None:
            warnings.append(
                "'%s' is not an option of this export, and is ignored: which nodes are bodies is PartCAD's body "
                "rule" % retired
            )

    names = naming.Transcoder(webots_common.wbt_names(), "_")
    planner = Planner(found, names, static=request.get("static", True) is not False, warnings=warnings).plan()
    os.makedirs(mesh_dir, exist_ok=True)

    timestep = _number(request.get("timestep"))
    if timestep is None or timestep <= 0:
        timestep = 0.001
    state = {
        "meshes": {},
        "mesh_names": naming.Transcoder(naming.FILE_NAMES, "_", 1),
        "mesh_dir": mesh_dir,
        "mesh_dir_name": mesh_dir_name,
        "url_of": lambda mesh: mesh,
        "properties": properties,
        "options": {
            "tolerance": request.get("tolerance", 0.1),
            "angularTolerance": request.get("angularTolerance", 0.1),
            "primitives": request.get("primitives", True) is not False,
            "ground_plane": request.get("ground_plane", True) is not False,
        },
        "density": request.get("density"),
        "medium": None,
        "gravity": gravity_of(request, world),
        "timestep": timestep,
        "frictions": set(),
        "body_materials": {},
        "masses": {},
        "centres": {},
        "shapes": {},
        "mesh_bodies": [],
        "warnings": warnings,
    }
    medium = world.get("medium")
    if medium:
        if _number(medium.get("density")) is None:
            warnings.append(
                "the scene is filled with %s, which states no density: it is not written, and Webots runs the scene "
                "in a vacuum" % (medium.get("material") or "a fluid")
            )
        else:
            state["medium"] = {
                "material": medium.get("material"),
                "density": float(medium["density"]),
                "viscosity": _number(medium.get("viscosity")) or 0.0,
            }
            warnings.append(MEDIUM_NO_DRAG % (medium.get("material") or "a fluid"))

    text = write_world(planner, request, path, state)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)

    if len(state["mesh_bodies"]) > 1:
        warnings.append(
            "%s collide as triangle meshes, which Webots' ODE collides well with the ground and with boxes, spheres "
            "and cylinders and badly with one another: where two of them touch, the contact is not to be trusted. "
            "A part whose solid is exactly a box, a sphere or a cylinder is collided as one"
            % ", ".join("'%s'" % name for name in state["mesh_bodies"])
        )
    renamed = naming.renamed_warning(webots_common.wbt_names(), names)
    if renamed:
        warnings.append(renamed)

    meshes = sorted({mesh for mesh, _primitive in state["meshes"].values()})
    files = list(meshes)
    if request.get("names_file"):
        write_names(path, root, planner, state)
        files.append(os.path.basename(naming.sidecar_path(path)))
    else:
        naming.remove_sidecar(path)

    return {
        "success": True,
        "exception": None,
        "mesh_dir": mesh_dir,
        "meshes": meshes,
        "files": files,
        "warnings": warnings,
        "unsupported": sorted(planner.unsupported),
    }


def write_names(path, root, planner, state):
    """Write the sidecar a simulation reads PartCAD's names, and what else it needs, back out of.

    The sidecar every engine plugin writes ('naming.write_sidecar'): which DEF
    each PartCAD body and joint became, each body's parts
    ('kinematics.parts_entry()'), and each reported joint's map
    ('kinematics.joint_map()'). Each body entry adds what a Webots run needs
    and a world does not say where a supervisor can read it: its 'mass' (kg,
    None where Webots weighs it), whether it is 'static', and its 'shapes' --
    each part's mesh (relative to the world), primitive, placement in the body
    and colour -- for the pictures. Each joint entry adds its 'kind', its two
    bodies and, for a hinge or a slider, its 'axis' in its parent's frame,
    which a run reads its speed along. And a top-level 'webots' says where the
    world's 'Pose' is and how it is turned, which a run that is handed another
    gravity turns again, and turns every reading back by.
    """
    import json

    bodies = {}
    for plan in planner.bodies():
        shapes = []
        for shape in state["shapes"].get(plan.body.name, []):
            primitive = shape["primitive"]
            shapes.append(
                {
                    "mesh": shape["mesh"],
                    "primitive": None if primitive is None else _primitive_data(primitive),
                    "pose": _pose_data(shape["pose"]),
                    "color": list(shape["color"]) if shape["color"] else None,
                }
            )
        bodies[plan.body.name] = {
            "path": [plan.name],
            "parts": kinematics.parts_entry(plan.body),
            "mass": state["masses"].get(plan.body.name),
            "centerOfMass": state["centres"].get(plan.body.name),
            "static": not plan.dynamic,
            "shapes": shapes,
            "friction": state["body_materials"].get(plan.body.name),
        }
        if plan.body.displacement:
            bodies[plan.body.name]["displacement"] = dict(plan.body.displacement)
    names = naming.merged_mapping(planner.names)
    label = str(root.get("label") or "world")
    names["scene"] = {label: label}
    sidecar = naming.write_sidecar(path, webots_common.SIDECAR_FORMAT, names, bodies, dict(planner.reported))
    with open(sidecar, encoding="utf-8") as f:
        data = json.load(f)
    data["webots"] = {
        "world": state["world_def"],
        "ground": state["ground_def"] if state["options"]["ground_plane"] else None,
        "gravity": state["gravity"],
        "rotation": list(state["rotation"]),
        "timestep": state["timestep"],
        "medium": state.get("medium"),
    }
    with open(sidecar, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1, sort_keys=True)
        f.write("\n")
    return sidecar


def _primitive_data(primitive):
    data = {key: value for key, value in primitive.items() if key != "pose"}
    data["pose"] = _pose_data(primitive["pose"])
    if "size" in data:
        data["size"] = [float(v) for v in data["size"]]
    return data
