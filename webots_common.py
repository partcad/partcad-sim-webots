#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""What the Webots world writer and the Webots simulation share (see 'partcad.yaml' beside this file).

Plain Python, so that the simulation -- which runs in a sandbox with no CAD
stack -- can import it as the exporter does:

  * the units at the boundary: millimetres and degrees in PartCAD, metres and
    radians in a Webots world;
  * what a Webots DEF name may be ('WBT_NAMES');
  * how a gravity that leans is written into a world whose gravity can only
    point down ('gravity_frame');
  * how numbers are written into a ``.wbt`` file, and read back out of one.
"""

import math
import re

# PartCAD is millimetres and degrees; a Webots world is metres and radians.
MM_PER_M = 1000.0
DEG_PER_RAD = 180.0 / math.pi

# The world file's first line: the release whose node set this writes. Webots
# reads a world of an older release and converts it, and refuses none of a
# newer one outright -- it warns -- so this is the release the plugin was
# written and checked against, R2027a, rather than a floor.
WEBOTS_RELEASE = "R2027a"
HEADER = "#VRML_SIM %s utf8" % WEBOTS_RELEASE

# What the sidecar calls this format ('naming.write_sidecar').
SIDECAR_FORMAT = "wbt"

# What a Webots DEF name may be. A DEF is a VRML97 identifier: it may not begin
# with a digit, a '+' or a '-', and may hold none of the characters VRML
# separates or quotes with -- which leaves letters, digits and '_' as the
# alphabet every Webots tool reads back as it was written ('def_preferred' is
# how a name beginning with a digit is mended). A DEF is how the
# supervisor finds a node ('getFromDef'), so it has to be unique in the world
# and is compared as written. The reserved words are VRML's own and the ones
# Webots reads as values; one of them as a DEF would be read as the keyword.
WBT_NAMES = None  # filled in below, once 'naming' is importable


def _rules():
    import naming

    return naming.Rules(
        "Webots",
        allowed=re.compile(r"[A-Za-z0-9_]"),
        reserved=(
            "DEF",
            "USE",
            "PROTO",
            "EXTERNPROTO",
            "IS",
            "ROUTE",
            "TO",
            "TRUE",
            "FALSE",
            "NULL",
            "field",
            "vrmlField",
            "hiddenField",
            "deprecatedField",
        ),
    )


def def_preferred(name):
    """What a DEF is asked to be for the PartCAD name 'name': itself, or after a '_' where it begins with a digit.

    A DEF may not begin with a digit, and no suffix mends that -- '2nd-2'
    begins with one too -- so such a name is asked for with a '_' in front,
    which is the one change that makes it one.
    """
    text = str(name)
    return "_" + text if text[:1].isdigit() else None


def wbt_names():
    """'WBT_NAMES', made on first use: 'naming' is PartCAD's, and on the path only inside a sandbox."""
    global WBT_NAMES  # pylint: disable=global-statement
    if WBT_NAMES is None:
        WBT_NAMES = _rules()
    return WBT_NAMES


# What this package names in a world beside PartCAD's bodies and joints. Each is
# derived from the world's transcoder after every PartCAD name is claimed, so a
# body somebody called 'PARTCAD_WORLD' keeps its name and this one yields.
WORLD_DEF = "PARTCAD_WORLD"
GROUND_DEF = "PARTCAD_GROUND"
SUPERVISOR_DEF = "PARTCAD_SUPERVISOR"

# The contact material the ground is made of, and every body that states no
# friction of its own. Webots states friction for a *pair* of materials (a
# 'ContactProperties' of 'WorldInfo'), not for a body, and its default pair is
# a coefficient of 1 with a bounce of 0.5 -- a ball dropped on the default floor
# comes back up half way. So every pair this writes is written out, at the
# larger of its two coefficients (MuJoCo's rule), with no bounce.
GROUND_MATERIAL = "partcad_ground"
# The ground's coefficient: MuJoCo's default plane, and Webots' own default
# pair. With the larger of the two taken, a body on the ground meets it at no
# less than this -- which is what lets a stack of PTFE blocks slide apart on a
# floor that holds the bottom one, as the examples PartCAD ships say it does.
GROUND_FRICTION = 1.0
# What a body that states no friction is given: MuJoCo's default, and Webots'.
DEFAULT_FRICTION = 1.0


def number(value):
    """A number as a ``.wbt`` file writes it: the shortest text that reads back as the same double."""
    value = float(value)
    if value == 0.0:
        return "0"
    if value != value or value in (float("inf"), float("-inf")):
        raise ValueError("A Webots world cannot hold %r" % value)
    return repr(value)


def numbers(values):
    return " ".join(number(v) for v in values)


def metres(point):
    """A point or a vector in millimetres, as metres."""
    return [float(v) / MM_PER_M for v in point]


def quat_to_axis_angle(q):
    """A unit quaternion (w, x, y, z) as Webots' SFRotation: an axis and an angle in radians.

    The identity is '0 0 1 0', which is Webots' own default and what every
    rotation that turns nothing is written as.
    """
    w, x, y, z = (float(v) for v in q)
    norm = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    along = math.sqrt(x * x + y * y + z * z)
    if along < 1e-15:
        return (0.0, 0.0, 1.0, 0.0)
    angle = 2.0 * math.atan2(along, w)
    return (x / along, y / along, z / along, angle)


def axis_angle_to_quat(axis, angle):
    """Webots' SFRotation as a unit quaternion (w, x, y, z)."""
    x, y, z = (float(v) for v in axis)
    norm = math.sqrt(x * x + y * y + z * z)
    if norm < 1e-15:
        return (1.0, 0.0, 0.0, 0.0)
    half = float(angle) / 2.0
    s = math.sin(half) / norm
    return (math.cos(half), x * s, y * s, z * s)


def rotation_text(q):
    return numbers(quat_to_axis_angle(q))


def matrix_to_quat(m):
    """A 3x3 rotation matrix, row by row in nine numbers as Webots' 'getOrientation' gives it, as (w, x, y, z)."""
    m00, m01, m02, m10, m11, m12, m20, m21, m22 = (float(v) for v in m)
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        q = ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        q = ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        q = ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)
    norm = math.sqrt(sum(v * v for v in q))
    q = tuple(v / norm for v in q)
    return q if q[0] >= 0.0 else tuple(-v for v in q)


def quat_to_matrix(q):
    """(w, x, y, z) as a 3x3 rotation matrix, as nested lists."""
    w, x, y, z = (float(v) for v in q)
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def rotate(q, vector):
    m = quat_to_matrix(q)
    return [sum(m[row][col] * float(vector[col]) for col in range(3)) for row in range(3)]


def conjugate(q):
    return (q[0], -q[1], -q[2], -q[3])


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


# Webots' gravity is one number along the world's down axis ('WorldInfo'
# 'gravity', in m/s^2; the axis is '-Z' in the ENU coordinate system this
# writes). A scene's gravity is a vector, and may lean -- the 'tilted' scene of
# PartCAD's examples is 15 degrees off vertical -- so a world whose gravity
# leans is written the only way Webots can hold one: everything in it, the
# ground included, inside one 'Pose' turned so that the scene's gravity points
# down Webots' -Z. Every body, joint and contact is then where the scene put it
# relative to everything else, and the simulation turns every reading back into
# the scene's frame. The rotation is the smallest turning the scene's gravity
# onto -Z; it is the identity for a gravity that already points down.
DOWN = (0.0, 0.0, -1.0)


def gravity_frame(gravity):
    """(magnitude in m/s^2, rotation (w, x, y, z) turning the scene's frame into Webots') for a gravity vector.

    None states no gravity: Webots' own 9.81 straight down, and the identity.
    A gravity of nought is no rotation and a magnitude of nought.
    """
    if gravity is None:
        return 9.81, (1.0, 0.0, 0.0, 0.0)
    g = [float(v) for v in gravity]
    if len(g) != 3 or not all(math.isfinite(v) for v in g):
        raise ValueError("A gravity is three finite numbers, in m/s^2, not %r" % (gravity,))
    magnitude = math.sqrt(sum(v * v for v in g))
    if magnitude < 1e-12:
        return 0.0, (1.0, 0.0, 0.0, 0.0)
    unit = [v / magnitude for v in g]
    dot = sum(a * b for a, b in zip(unit, DOWN))
    if dot > 1.0 - 1e-12:
        return magnitude, (1.0, 0.0, 0.0, 0.0)
    if dot < -1.0 + 1e-12:
        # Straight up: half a turn about X, which keeps Y where it was.
        return magnitude, (0.0, 1.0, 0.0, 0.0)
    axis = [
        unit[1] * DOWN[2] - unit[2] * DOWN[1],
        unit[2] * DOWN[0] - unit[0] * DOWN[2],
        unit[0] * DOWN[1] - unit[1] * DOWN[0],
    ]
    return magnitude, axis_angle_to_quat(axis, math.acos(max(-1.0, min(1.0, dot))))


def gravity_vector(value, what):
    """A gravity as three finite numbers in m/s^2, or ValueError naming 'what' said it."""
    try:
        g = [float(v) for v in value]
    except (TypeError, ValueError):
        raise ValueError("%s is %r, which is not three numbers in m/s^2" % (what, value))
    if len(g) != 3 or not all(math.isfinite(v) for v in g):
        raise ValueError("%s is %r, which is not three finite numbers in m/s^2" % (what, value))
    return g
