#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""The Webots simulation plugin (see 'partcad.yaml' beside this file).

Runs a world under gravity for a while and says where everything ended up.

The world arrives as a ``.wbt`` file -- PartCAD exported it with this package's
own exporter, every free body free to move, every joint written as Webots' own
-- with a sidecar beside it saying which DEF each PartCAD body and joint
became. This adds a supervisor to a copy of it, runs Webots on that copy in
batch mode, and turns what the supervisor recorded into the same readings the
MuJoCo and Gazebo plugins report: ``before`` at the start, ``after`` when the
simulated clock reaches ``duration``, and ``samples`` between, each with
``time``, ``bodies`` (position in **millimetres**, orientation ``w x y z``, in
the scene's frame, under PartCAD's names) and ``joints`` (under PartCAD's
names, in degrees and millimetres from PartCAD's zero, by PartCAD's own
'kinematics.reading').

**Where Webots comes from.** Not from pip: there is no wheel that carries one.
So it is found where Webots installs itself -- ``webots`` on PATH, under
``WEBOTS_HOME``, '/usr/local/webots', '/snap/bin', '/Applications/Webots.app'
-- which in PartCAD's ``docker`` sandbox is this package's image (see
``dockerImage`` in ``partcad.yaml``). A machine with neither is told which to
arrange rather than shown a traceback.

**How a run is read.** Webots tells a supervisor where every Solid is, how it
is turned, where its centre of mass is and how fast that and the Solid are
moving, and a hinge's or a slider's position; 'partcad_supervisor.py' records
those at each instant asked for, in Webots' frame, and this turns them into
the scene's (the world's 'Pose' is turned so that the scene's gravity points
down, see 'export_wbt.py'), into millimetres and degrees, and into joint
readings: a hinge's and a slider's value is Webots' own, which the export
keeps at PartCAD's zero, and its speed the two bodies' velocities along the
joint's axis -- exact, not a difference of positions; a ball's rotation and
speed are its two bodies' turned against each other, and a floating joint's
its child's pose and velocity against its parent's.

**Isolated.** Every run is a Webots of its own: its own copy of the world, its
own home and temporary directory, its own port, and its own X server
(``xvfb-run -a``), so two runs on one machine see nothing of each other.

**Bounded.** Every run is bounded by the wall-clock budget PartCAD hands it
(``timeout``), less a margin, which the supervisor itself watches -- so a run
that is too slow says how far it got -- and which this script enforces from
outside as well, killing Webots' whole process group: a Webots in batch mode
whose supervisor has died runs on for ever. A Webots that has not started the
supervisor within ``startup_timeout`` is reported as one that hung while it
started, with the end of what it wrote.

**The poses PartCAD draws the run from.** A PartCAD that draws a run itself
(its ``feed: poses``, on this package's declaration) asks for no picture and no
video, and for the run's poses instead: the supervisor writes where every body
and joint is at the feed's rate as Webots steps, a line a frame, and this reads
each line while Webots is still running and hands it to PartCAD's feed under
PartCAD's names, in the scene's frame and units ('PosesFeed').

**What a run keeps.** Asked for a record (PartCAD's 'record'), the run keeps
the world as Webots ran it, beside the one exported (``<scene>.run.wbt``), with
the meshes it names and the sidecar, as ``wbt``, and what Webots wrote, as
``log`` ('keep'), for ``pc qual sim export``.
"""

import json
import math
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import webots_common  # noqa: E402

MM_PER_M = webots_common.MM_PER_M
DEG_PER_RAD = webots_common.DEG_PER_RAD

DEFAULT_DURATION = 10.0
DEFAULT_TIMESTEP = 0.001
# What a run may not be asked for: more steps or readings than this, or a step
# of more than a second. Refused before Webots is started.
MAX_STEPS = 50_000_000
MAX_SAMPLES = 10_000
MAX_TIMESTEP = 1.0
DEFAULT_TIMEOUT = 300.0
BUDGET_MARGIN = 0.1
BUDGET_MARGIN_MIN = 1.0
BUDGET_MARGIN_MAX = 30.0
STARTUP_TIMEOUT = 120.0
POLL = 0.1
STDOUT_LINES = 30

SUPERVISOR = "partcad_supervisor"

# What the supervisor streams the run's poses into, in the run's scratch
# directory: a line of JSON a frame.
FRAME_STREAM = "frames.jsonl"

# The types a run keeps in PartCAD's record of it, for 'pc qual sim export'.
KEPT_WORLD = "wbt"
KEPT_LOG = "log"
# What each is kept under, beside the world exported: '<scene>' and these.
RUN_WORLD_SUFFIX = ".run.wbt"
LOG_SUFFIX = ".webots.log"

# A mesh's file as the exporter names it in a world.
MESH_URL = re.compile(r'url \[ "([^"]*)" \]')

NO_WEBOTS = (
    "Webots is not installed here: no 'webots' on PATH, under WEBOTS_HOME or where Webots installs itself. Install "
    "Webots %s (https://cyberbotics.com/), or run the simulation in PartCAD's 'docker' sandbox, which builds it from "
    "this package's image ('dockerImage' in partcad.yaml)" % webots_common.WEBOTS_RELEASE
)

# What Webots writes that says nothing about this run's answer: the software
# renderer it falls back to in a container and how it copes with that, and the
# sound card a container has none of.
NOISE = re.compile(
    r"OpenGL|GPU|graphics|Mesa|shadows|[Aa]nti-aliasing|ambient occlusion|[Tt]exture quality|System below|"
    r"re-activate|Starting controller|Terminating|added missing Viewpoint|could not connect to display|xcb|"
    r"Qt platform plugin|sound engine|OpenAL"
)


class WebotsMissing(Exception):
    """There is no Webots on this machine to run the world in."""


class OutOfTime(Exception):
    """The run used up the time it was allowed."""


def run_parameters(request, world_timestep):
    """The run's duration, step, supervisor step in whole milliseconds and samples, or a ValueError saying which.

    Refused rather than clamped, as the MuJoCo plugin refuses them: a run asked
    for something it cannot do should say so.
    """

    def number(name, value):
        if isinstance(value, bool):
            raise ValueError("'%s' is %r, which is not a number" % (name, value))
        try:
            value = float(value)
        except (TypeError, ValueError):
            raise ValueError("'%s' is %r, which is not a number" % (name, value))
        if not math.isfinite(value):
            raise ValueError("'%s' is %r, which is not a finite number" % (name, value))
        return value

    duration = request.get("duration")
    duration = DEFAULT_DURATION if duration is None else number("duration", duration)
    if duration <= 0:
        raise ValueError("'duration' is %g s: a run has to last for some time" % duration)
    timestep = request.get("timestep")
    timestep = (world_timestep or DEFAULT_TIMESTEP) if timestep is None else number("timestep", timestep)
    if timestep <= 0 or timestep > MAX_TIMESTEP:
        raise ValueError(
            "'timestep' is %g s: it has to be more than nought and at most %g s" % (timestep, MAX_TIMESTEP)
        )
    # Webots steps a supervisor in whole milliseconds, each a whole number of
    # the world's steps: so a step is a whole number of milliseconds, or one
    # that divides a millisecond.
    milliseconds = timestep * 1000.0
    if abs(milliseconds - round(milliseconds)) < 1e-9 and round(milliseconds) >= 1:
        step_ms = int(round(milliseconds))
    elif milliseconds < 1.0 and abs(1.0 / milliseconds - round(1.0 / milliseconds)) < 1e-6:
        step_ms = 1
    else:
        raise ValueError(
            "'timestep' is %g s, and Webots steps a supervisor in whole milliseconds: a step has to be a whole number "
            "of milliseconds, or one that divides a millisecond (0.5 ms, 0.25, 0.2, 0.1 ...)" % timestep
        )
    steps = math.ceil(duration / timestep)
    if steps > MAX_STEPS:
        raise ValueError(
            "'duration' of %g s at a 'timestep' of %g s is %d steps, more than the %d a run may take"
            % (duration, timestep, steps, MAX_STEPS)
        )
    samples = request.get("samples")
    samples = 0 if samples is None else number("samples", samples)
    if samples != int(samples) or samples < 0:
        raise ValueError("'samples' is %g: it is a number of readings, a whole number from nought up" % samples)
    samples = int(samples)
    readings = math.floor(duration * 1000.0 / step_ms + 1e-9)
    if samples > min(MAX_SAMPLES, readings):
        raise ValueError(
            "'samples' is %d, more than the %d readings a run of %g s stepped every %d ms can report"
            % (samples, min(MAX_SAMPLES, readings), duration, step_ms)
        )
    return duration, timestep, step_ms, steps, samples


def budget_of(request):
    value = request.get("timeout")
    if isinstance(value, bool):
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) and value > 0 else None


def deadline_of(request, started):
    """When the run stops itself (time.monotonic()), and the budget it was given."""
    budget = budget_of(request) or DEFAULT_TIMEOUT
    margin = min(BUDGET_MARGIN_MAX, max(BUDGET_MARGIN_MIN, BUDGET_MARGIN * budget))
    return started + (budget - margin if budget > margin else budget / 2.0), budget


#
# Finding Webots
#

INSTALLED = (
    "/usr/local/webots/webots",
    "/snap/bin/webots",
    "/Applications/Webots.app/Contents/MacOS/webots",
    "C:/Program Files/Webots/msys64/mingw64/bin/webots.exe",
)


def find_webots(environment=None):
    """The Webots launcher on this machine, or None."""
    environment = os.environ if environment is None else environment
    found = shutil.which("webots", path=environment.get("PATH"))
    if found:
        return found
    home = environment.get("WEBOTS_HOME")
    if home:
        for candidate in ("webots", os.path.join("Contents", "MacOS", "webots")):
            path = os.path.join(home, candidate)
            if os.path.isfile(path) and os.access(path, os.X_OK):
                return path
    for path in INSTALLED:
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return path
    return None


def webots_version(launcher):
    """Webots' release, 'R2027a', out of its installation, or None."""
    home = os.environ.get("WEBOTS_HOME") or os.path.dirname(os.path.realpath(launcher))
    for path in (
        os.path.join(home, "resources", "version.txt"),
        os.path.join(home, "Contents", "Resources", "version.txt"),
    ):
        try:
            with open(path, encoding="utf-8") as f:
                return f.read().strip() or None
        except OSError:
            continue
    return None


def command_of(launcher, world, port, environment):
    """The command a run is started with: Webots in batch mode, on an X server of its own where there is one.

    Webots draws with Qt, which needs a display even with nothing rendered,
    and has no offscreen platform. So on Linux it gets a virtual X server of
    its own ('xvfb-run -a', which picks a free display -- two runs do not share
    one), or, where there is none, the display the machine has.
    """
    command = [
        launcher,
        "--batch",
        "--mode=fast",
        "--no-rendering",
        "--stdout",
        "--stderr",
        "--minimize",
        "--port=%d" % port,
        world,
    ]
    if sys.platform.startswith("linux"):
        xvfb = shutil.which("xvfb-run", path=environment.get("PATH"))
        if xvfb:
            return [xvfb, "-a", "-s", "-screen 0 640x480x24"] + command
        if not environment.get("DISPLAY") and not environment.get("WAYLAND_DISPLAY"):
            raise WebotsMissing(
                "Webots needs a display to start, even with nothing rendered, and there is none here and no "
                "'xvfb-run' to make one: install Xvfb (the 'xvfb' package), or run in PartCAD's 'docker' sandbox"
            )
    return command


def free_port():
    """A TCP port nothing is listening on, for Webots' own server: each run its own."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


#
# The sidecar
#


class Names:
    """What the exporter wrote beside the world: PartCAD's names for its DEFs, and what a run needs to read it.

    A world with no sidecar -- one somebody wrote by hand -- is refused: a run
    of it would not know which Solids are bodies, nor where its own frame is.
    """

    def __init__(self, sidecar):
        self.sidecar = sidecar or {}
        self.bodies = {name: entry for name, entry in (self.sidecar.get("bodies") or {}).items() if _path(entry)}
        self.joints = dict(self.sidecar.get("joints") or {})
        self.webots = dict(self.sidecar.get("webots") or {})
        try:
            import naming

            self.parts = naming.parts_of(self.sidecar)
        except (ImportError, AttributeError):
            self.parts = {}

    def def_of(self, body):
        return _path(self.bodies.get(body))

    def rotation(self):
        """How the world's 'Pose' turns the scene's frame into Webots' (w, x, y, z)."""
        return tuple(self.webots.get("rotation") or (1.0, 0.0, 0.0, 0.0))


def _path(entry):
    path = entry.get("path") if isinstance(entry, dict) else None
    return str(path[-1]) if isinstance(path, list) and path else None


def read_names(scene_file):
    import naming

    sidecar = naming.read_sidecar(scene_file)
    if not sidecar or not sidecar.get("webots"):
        raise ValueError(
            "The world %s has no sidecar this plugin wrote ('%s.names.json'): it runs worlds its own exporter writes "
            "('sim-webots:wbt' with names_file: true), and cannot tell which Solids of another are bodies"
            % (scene_file, os.path.basename(scene_file))
        )
    return Names(sidecar)


#
# The world a run steps
#


def gravity_override(request):
    """A gravity the 'qual: sim:' entry passed in 'params', or None: it beats the scene's."""
    if request.get("gravity") is None:
        return None
    return webots_common.gravity_vector(request["gravity"], "the simulation's 'gravity'")


def prepare_world(text, scene_dir, names, timestep, gravity):
    """The world a run steps: the exported one, with its meshes found, its step and gravity set, and the supervisor.

    Returns (text, the rotation it is turned by). The meshes are named
    relative to the exported world, which this copy is not beside. A gravity
    the run is handed turns the world's 'Pose' again and changes its
    magnitude; the scene's, which the export wrote, is otherwise kept.
    """

    def absolute(match):
        url = match.group(1)
        if os.path.isabs(url) or re.match(r"^[a-z]+://", url):
            return match.group(0)
        return 'url [ "%s" ]' % os.path.abspath(os.path.join(scene_dir, url)).replace("\\", "/")

    text, rotation = ran_world(MESH_URL.sub(absolute, text), names, timestep, gravity)
    text += 'DEF %s Robot {\n  name "partcad supervisor"\n  controller "%s"\n  supervisor TRUE\n}\n' % (
        webots_common.SUPERVISOR_DEF,
        SUPERVISOR,
    )
    return text, rotation


def ran_world(text, names, timestep, gravity):
    """The exported world with the step and the gravity a run uses set over what it says: (text, its rotation).

    What 'prepare_world' adds the supervisor to, and what a run keeps
    ('keep'): the world as Webots ran it, but for its meshes' names and the
    supervisor that read it.
    """
    text = re.sub(r"(\n  basicTimeStep )[^\n]*", r"\g<1>%s" % webots_common.number(timestep * 1000.0), text, count=1)
    rotation = names.rotation()
    if gravity is not None:
        magnitude, rotation = webots_common.gravity_frame(gravity)
        text = re.sub(r"(\n  gravity )[^\n]*", r"\g<1>%s" % webots_common.number(magnitude), text, count=1)
        world = re.escape(names.webots.get("world") or webots_common.WORLD_DEF)
        text, count = re.subn(
            r"(DEF %s Pose \{\s*rotation )[^\n]*" % world,
            r"\g<1>%s" % webots_common.rotation_text(rotation),
            text,
            count=1,
        )
        if not count:
            raise ValueError("The world has no 'Pose' called '%s' to turn for the run's gravity" % world)
    return text, rotation


def schedule(duration, step_ms, samples):
    """The instants readings are taken at: the start, 'samples' evenly spaced between, and the end."""
    times = [0.0]
    if samples:
        spacing = duration / (samples + 1)
        times.extend(spacing * (index + 1) for index in range(samples))
    times.append(duration)
    return times


#
# Running Webots
#


class Run:
    """One Webots process group, with what it writes kept in files, and stopped on every way out."""

    def __init__(self, command, cwd, environment, log):
        self.log = log
        self.output = open(log, "wb")
        self.process = subprocess.Popen(
            command,
            cwd=cwd,
            env=environment,
            stdin=subprocess.DEVNULL,
            stdout=self.output,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def alive(self):
        return self.process.poll() is None

    def stop(self):
        """Stop Webots and everything it started: its X server, its controller."""
        if self.process.poll() is None:
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(self.process.pid, sig)
                except (ProcessLookupError, PermissionError, OSError):
                    break
                try:
                    self.process.wait(timeout=5)
                    break
                except subprocess.TimeoutExpired:
                    continue
        else:
            # Whatever it left running in its group -- an X server -- goes too.
            try:
                os.killpg(self.process.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError, OSError):
                pass
        self.output.close()

    def said(self, lines=STDOUT_LINES):
        """The end of what Webots wrote, without what says nothing about this run."""
        try:
            with open(self.log, encoding="utf-8", errors="replace") as f:
                text = f.read()
        except OSError:
            return []
        return [line for line in text.splitlines() if line.strip() and not NOISE.search(line)][-lines:]


def wait(run, result_file, deadline, startup_deadline, started_file, poll=None):
    """Wait for the supervisor's answer; raise OutOfTime or an Exception saying how Webots ended without one.

    'poll' is called each time round, while Webots runs: what reads the
    frames the supervisor streams.
    """
    while True:
        if poll is not None:
            poll()
        if os.path.isfile(result_file):
            # Webots quits once the supervisor asks; give it a moment to.
            end = time.monotonic() + 10.0
            while run.alive() and time.monotonic() < end:
                time.sleep(POLL)
            return
        if not run.alive():
            raise Exception(
                "Webots ended (%s) without the supervisor's answer. Webots said: %s"
                % (ended_how(run.process.returncode), " | ".join(run.said()) or "nothing")
            )
        now = time.monotonic()
        if now > deadline:
            raise OutOfTime("Webots did not finish the run within its budget")
        if startup_deadline is not None and now > startup_deadline and not os.path.exists(started_file):
            raise Exception(
                "Webots did not start the supervisor within 'startup_timeout' of starting, so it hung while it "
                "loaded the world. Webots said: %s" % (" | ".join(run.said()) or "nothing")
            )
        time.sleep(POLL)


def ended_how(returncode):
    if returncode is None:
        return "still running"
    if returncode < 0:
        try:
            return "killed by %s" % signal.Signals(-returncode).name
        except ValueError:
            return "killed by signal %d" % -returncode
    return "exit status %d" % returncode


#
# Readings
#


def _pose(entry, inverse):
    """A body's pose in the scene's frame, ((w, x, y, z), (x, y, z) in mm), from what the supervisor read."""
    q = webots_common.quat_mul(inverse, webots_common.matrix_to_quat(entry["o"]))
    t = webots_common.rotate(inverse, entry["p"])
    if q[0] < 0:
        q = tuple(-v for v in q)
    return q, tuple(v * MM_PER_M for v in t)


def _in_scene(inverse, vector):
    return webots_common.rotate(inverse, vector)


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _sub(a, b):
    return [x - y for x, y in zip(a, b)]


def _add(a, b):
    return [x + y for x, y in zip(a, b)]


def _origin_velocity(entry):
    """The velocity of a body's frame origin, m/s, in Webots' frame: its centre's, and its spin about it."""
    v = entry.get("v") or [0.0] * 6
    return _add(v[:3], _cross(v[3:6], _sub(entry["p"], entry.get("c") or entry["p"])))


class Reader:
    """Turns the supervisor's raw record into PartCAD's readings (see the module docstring)."""

    def __init__(self, names, rotation, gravity, loads):
        self.names = names
        # Webots' frame -> the scene's.
        self.inverse = webots_common.conjugate(rotation)
        self.gravity = gravity
        self.loads = loads
        self.warnings = []

    def reading(self, raw, first_step=None):
        bodies = {}
        for body, entry in self.names.bodies.items():
            said = raw["bodies"].get(_path(entry))
            if said is None:
                continue
            q, t = _pose(said, self.inverse)
            bodies[body] = {"pos": list(t), "quat": list(q)}
        reading = {"time": float(raw["time"]), "bodies": bodies, "joints": self.joints(raw)}
        if self.loads:
            self.fill_loads(reading, raw, first_step)
        return reading

    def joints(self, raw):
        import kinematics

        out = {}
        for name, entry in self.names.joints.items():
            kind = entry.get("kind")
            try:
                if kind in ("hinge", "slider"):
                    value = raw["joints"].get(_path(entry))
                    if value is None:
                        continue
                    rate = self.joint_rate(raw, entry)
                    out[name] = kinematics.reading([entry["map"]], [float(value)], [rate])
                elif kind == "ball":
                    found = self.ball(raw, entry)
                    if found is not None:
                        rotation, rate = found
                        out[name] = kinematics.reading([entry["map"]], [rotation], [rate])
                elif kind == "floating":
                    found = self.floating(raw, entry)
                    if found is not None:
                        poses, twists = found
                        out[name] = kinematics.reading([entry["map"]], [poses], [twists])
            except Exception as e:  # pylint: disable=broad-except
                self.note("the joint '%s' could not be read: %s: %s" % (name, type(e).__name__, e))
        return out

    def _raw(self, raw, body):
        return raw["bodies"].get(self.names.def_of(body))

    def joint_rate(self, raw, entry):
        """A hinge's or a slider's speed, rad/s or m/s: its two bodies' relative velocity along its axis."""
        parent, child = self._raw(raw, entry.get("parent")), self._raw(raw, entry.get("child"))
        if parent is None or child is None:
            return None
        axis = webots_common.rotate(webots_common.matrix_to_quat(parent["o"]), entry["axis"])
        vp, vc = parent.get("v") or [0.0] * 6, child.get("v") or [0.0] * 6
        if entry.get("kind") == "hinge":
            return _dot(_sub(vc[3:6], vp[3:6]), axis)
        # A point fixed to the child -- its origin -- moving with the child, and
        # as if fixed to the parent.
        point = child["p"]
        moving = _add(vc[:3], _cross(vc[3:6], _sub(point, child.get("c") or point)))
        carried = _add(vp[:3], _cross(vp[3:6], _sub(point, parent.get("c") or parent["p"])))
        return _dot(_sub(moving, carried), axis)

    def ball(self, raw, entry):
        """A ball's rotation (its frame on the child against its frame on the parent) and its angular velocity.

        The angular velocity is the child's against the parent's, about the
        axes of the ball's moving frame -- the one on the child -- in rad/s,
        which is how 'kinematics.reading' takes it.
        """
        ball = entry.get("ball") or {}
        parent, child = self._raw(raw, entry.get("parent")), self._raw(raw, entry.get("child"))
        if parent is None or child is None:
            return None
        qp = webots_common.matrix_to_quat(parent["o"])
        qc = webots_common.matrix_to_quat(child["o"])
        on_parent = webots_common.quat_mul(qp, tuple(ball["in_parent"][0]))
        on_child = webots_common.quat_mul(qc, tuple(ball["in_child"][0]))
        rotation = webots_common.quat_mul(webots_common.conjugate(on_parent), on_child)
        norm = math.sqrt(sum(v * v for v in rotation))
        rotation = tuple(v / norm for v in rotation)
        vp, vc = parent.get("v") or [0.0] * 6, child.get("v") or [0.0] * 6
        relative = _sub(vc[3:6], vp[3:6])
        rate = webots_common.rotate(webots_common.conjugate(on_child), relative)
        return rotation, rate

    def floating(self, raw, entry):
        """A floating child's pose and its parent's, in metres, and their frames' twists, as 'reading' takes them."""
        child = self._raw(raw, entry.get("body"))
        parent = self._raw(raw, (entry.get("map") or {}).get("parent"))
        if child is None or parent is None:
            self.note(
                "the floating joint '%s' is not reported: its two bodies are not both in the world" % entry.get("joint")
            )
            return None
        poses = []
        twists = []
        for said in (child, parent):
            q, t = _pose(said, self.inverse)
            poses.append((q, tuple(v / MM_PER_M for v in t)))
            v = said.get("v") or [0.0] * 6
            twists.append(
                (tuple(_in_scene(self.inverse, _origin_velocity(said))), tuple(_in_scene(self.inverse, v[3:6])))
            )
        return tuple(poses), tuple(twists)

    def fill_loads(self, reading, raw, first_step):
        """Each body's mass, centre of mass, accelerations and the loads on it Webots can say: its weight."""
        previous = raw.get("previous")
        span = None
        if previous is not None and raw.get("previous_time") is not None:
            span = float(raw["time"]) - float(raw["previous_time"])
            after = raw["bodies"]
            earlier = previous
        elif first_step is not None:
            # The first reading: the step after it, forwards.
            span = float(first_step["time"]) - float(raw["time"])
            after = None
            earlier = None
        for body, entry in self.names.bodies.items():
            said = raw["bodies"].get(_path(entry))
            out = reading["bodies"].get(body)
            if said is None or out is None:
                continue
            mass = entry.get("mass")
            static = bool(entry.get("static"))
            centre = entry.get("centerOfMass")
            if static:
                # Webots does not weigh a Solid it does not move: its centre is
                # where the export put it, in the body.
                q, t = out["quat"], out["pos"]
                com = [a + b for a, b in zip(webots_common.rotate(q, centre or (0.0, 0.0, 0.0)), t)]
                acc = angvel = angacc = [0.0, 0.0, 0.0]
            else:
                com = [v * MM_PER_M for v in _in_scene(self.inverse, said.get("c") or said["p"])]
                v = said.get("v") or [0.0] * 6
                angvel = [w * DEG_PER_RAD for w in _in_scene(self.inverse, v[3:6])]
                acc = angacc = None
                if span and span > 0:
                    name = _path(entry)
                    if after is not None:
                        v0, v1 = earlier.get(name), v
                    else:
                        v0, v1 = v, first_step["velocities"].get(name)
                    if v0 is not None and v1 is not None:
                        acc = _in_scene(self.inverse, [(b - a) / span for a, b in zip(v0[:3], v1[:3])])
                        angacc = [
                            w * DEG_PER_RAD
                            for w in _in_scene(self.inverse, [(b - a) / span for a, b in zip(v0[3:6], v1[3:6])])
                        ]
            loads = []
            if mass:
                loads.append(
                    {
                        "kind": "gravity",
                        "from": body,
                        "at": com,
                        "force": [float(mass) * g for g in self.gravity],
                        "torque": [0.0, 0.0, 0.0],
                    }
                )
            lift = self.buoyancy(body, entry, out, static)
            if lift is not None:
                loads.append(lift)
            out.update({"mass": mass, "com": com, "angvel": angvel, "loads": loads})
            if acc is not None:
                out["acc"] = acc
            if angacc is not None:
                out["angacc"] = angacc

    def buoyancy(self, body, entry, out, static):
        """The fluid's lift on a body, at its centre of buoyancy, as Webots applies it; or None.

        The weight of the fluid the body displaces, against gravity, at the
        centroid of what it displaces -- what PartCAD measured of its solid
        ('displacement' in the sidecar), which is what Webots lifts it by while
        it is wholly in the fluid, and the fluid fills the world.
        """
        medium = self.names.webots.get("medium")
        displacement = entry.get("displacement") or {}
        if static or not medium or not displacement.get("volume"):
            return None
        volume = float(displacement["volume"]) / MM_PER_M**3
        density = float(medium["density"])
        centre = displacement.get("centerOfVolume") or (0.0, 0.0, 0.0)
        at = [a + b for a, b in zip(webots_common.rotate(out["quat"], centre), out["pos"])]
        return {
            "kind": "buoyancy",
            "from": body,
            "at": at,
            "force": [-density * volume * g for g in self.gravity],
            "torque": [0.0, 0.0, 0.0],
        }

    def note(self, message):
        if message not in self.warnings:
            self.warnings.append(message)


#
# Pictures
#


def layout(scene_file, names, warnings):
    """What each body looks like, in its own frame, in millimetres: what 'arrange' places at each instant."""
    import numpy as np

    import snapshot_raster

    directory = os.path.dirname(os.path.abspath(scene_file))
    meshes = {}
    out = {}
    for body, entry in names.bodies.items():
        drawn = []
        for shape in entry.get("shapes") or []:
            path = os.path.join(directory, shape.get("mesh") or "")
            if not os.path.isfile(path):
                warnings.append("a mesh the snapshots cannot draw is left out of them: %s" % shape.get("mesh"))
                continue
            if path not in meshes:
                triangles, closed = snapshot_raster.outward(snapshot_raster.read_stl(path) * MM_PER_M)
                meshes[path] = (np.asarray(triangles), closed)
            triangles, closed = meshes[path]
            pose = shape.get("pose") or [[1, 0, 0, 0], [0, 0, 0]]
            drawn.append(
                {
                    "triangles": triangles,
                    "closed": closed,
                    "pose": (tuple(pose[0]), tuple(pose[1])),
                    "color": shape.get("color"),
                }
            )
        out[body] = drawn
    return out


def arrange(shapes, poses, ground):
    """The scene at one instant, in the terms 'snapshot_raster' draws: every body's shapes where it is."""
    import numpy as np

    import snapshot_raster

    solids = []
    for ident, (body, drawn) in enumerate(sorted(shapes.items()), start=1):
        pose = poses.get(body)
        if pose is None:
            continue
        for shape in drawn:
            q, t = _compose(pose, shape["pose"])
            rotation = np.array(webots_common.quat_to_matrix(q))
            solids.append(
                {
                    "triangles": snapshot_raster.place(shape["triangles"], rotation, t),
                    "closed": shape["closed"],
                    "color": shape["color"],
                    "id": ident,
                }
            )
    planes = [{"origin": np.zeros(3), "axes": np.eye(3), "color": None}] if ground else []
    return {"solids": solids, "planes": planes}


def _compose(a, b):
    q = webots_common.quat_mul(a[0], b[0])
    t = _add(webots_common.rotate(a[0], b[1]), a[1])
    return q, t


def poses_of(raw, names, inverse):
    out = {}
    for body, entry in names.bodies.items():
        said = raw["bodies"].get(_path(entry))
        if said is not None:
            out[body] = _pose(said, inverse)
    return out


def take_snapshots(path, snapshot, scene_file, names, first, last, inverse, warnings):
    """Draw the pictures PartCAD asked for; never a reason for the run to fail."""
    if not snapshot or not path or first is None or last is None:
        return {}
    try:
        import snapshot_raster

        shapes = layout(scene_file, names, warnings)
        ground = bool(names.webots.get("ground"))
        scenes = {
            "before": arrange(shapes, poses_of(first, names, inverse), ground),
            "after": arrange(shapes, poses_of(last, names, inverse), ground),
        }
        return snapshot_raster.take(path, snapshot, scenes)
    except Exception as e:  # pylint: disable=broad-except
        warnings.append("the snapshots could not be drawn: %s: %s" % (type(e).__name__, e))
        return {}


def record_video(path, video, scene_file, names, frames, inverse, deadline, warnings):
    """Draw and encode the video PartCAD asked for, from the poses at each frame's instant; or None and a warning."""
    if not video or not path or not frames:
        return None
    try:
        import snapshot_raster

        shapes = layout(scene_file, names, warnings)
        ground = bool(names.webots.get("ground"))
        poses = [poses_of(frame, names, inverse) for frame in frames]
        return snapshot_raster.record(
            path, video, len(poses), lambda index: arrange(shapes, poses[index], ground), deadline
        )
    except Exception as e:  # pylint: disable=broad-except
        warnings.append("the video could not be recorded: %s: %s" % (type(e).__name__, e))
        return None


#
# The poses PartCAD draws the run from
#


def feed_producer(request):
    """The poses feed PartCAD asked for, as a producer of it (PartCAD's 'feed'), or None where it asked for none.

    A PartCAD that draws a run itself (its 'feed: poses', on this package's
    declaration) asks for where every body is, frame by frame, instead of
    pictures and a video. One from before feeds asks for none and has no 'feed'
    module to import; it is answered with the pictures and the video it asked
    for, drawn here, as it always was.
    """
    if not isinstance(request, dict) or not request.get("feed"):
        return None
    try:
        import feed
    except ImportError:
        return None
    producer = feed.Producer(request)
    return producer if producer.active else None


def added_to_scene(names):
    """What the exporter added to the scene PartCAD wrote, for the feed's manifest: the ground and the light.

    The ground is a plane through the scene's origin facing up, in the scene's
    frame -- inside the world's 'Pose', which turns with a leaning gravity --
    where the export wrote one; a 'DirectionalLight' always ('write_world' in
    'export_wbt.py'). Not its 'Background', a plain colour behind the scene:
    PartCAD draws no sky, and says so of every picture of a run whose manifest
    names one.
    """
    added = []
    if names.webots.get("ground"):
        added.append({"kind": "plane", "origin": [0.0, 0.0, 0.0], "normal": [0.0, 0.0, 1.0], "name": "ground"})
    added.append({"kind": "light", "name": "light"})
    return added


def frame_joints(reading):
    """Each joint's position out of a 'joints' reading, as a feed's frame says it: a number, or one per parameter."""
    found = {}
    for name, state in (reading or {}).items():
        position = state.get("pos") if isinstance(state, dict) else None
        if isinstance(position, dict):
            values = [position[key] for key in sorted(position)]
            if values and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in values):
                found[name] = [float(v) for v in values]
        elif isinstance(position, (int, float)) and not isinstance(position, bool):
            found[name] = float(position)
    return found


class PosesFeed:
    """The run's poses feed, from what the supervisor streams as Webots steps ('Stream' in 'partcad_supervisor.py').

    'take' reads every line the supervisor has finished since it was last
    asked -- a frame's time and where every body and joint was, raw, in
    Webots' frame -- and writes each frame due as PartCAD's feed has it: under
    PartCAD's names, in the scene's frame, in millimetres, each joint's
    position as its reading has it. The run calls it while it waits for
    Webots, and once more when Webots is done. Nothing here can fail the run:
    what cannot be read or written stops the feed, and 'problem' says why.
    """

    def __init__(self, producer, path, names, rotation, gravity):
        self.producer = producer
        self.path = path
        self.names = names
        self.inverse = webots_common.conjugate(rotation)
        # A reader of its own: what a frame's joints cannot be read for is
        # the run's own readings' to say, once.
        self.reader = Reader(names, rotation, gravity, False)
        self.offset = 0
        self.rest = b""
        self.unread = None

    @property
    def problem(self):
        said = self.producer.problem if self.producer is not None else None
        if self.unread is not None:
            said = self.unread if said is None else "%s; %s" % (said, self.unread)
        return said

    def take(self):
        if self.producer is None or not self.producer.active or self.unread is not None:
            return
        try:
            with open(self.path, "rb") as f:
                f.seek(self.offset)
                data = f.read()
        except FileNotFoundError:
            return
        except OSError as e:
            self.unread = "the run's poses could not be read: %s" % e
            return
        self.offset += len(data)
        lines = (self.rest + data).split(b"\n")
        # The last piece is a line the supervisor has not finished writing.
        self.rest = lines.pop()
        for line in lines:
            if not line.strip():
                continue
            try:
                raw = json.loads(line.decode("utf-8"))
                t = float(raw["time"])
                if not self.producer.due(t):
                    continue
                bodies = {
                    body: {"pos": list(pos), "quat": list(q)}
                    for body, (q, pos) in poses_of(raw, self.names, self.inverse).items()
                }
            except Exception as e:  # pylint: disable=broad-except
                # Called while the run goes on and as it ends: it says what
                # stopped it, and never stops the run.
                self.unread = "the supervisor streamed a frame that is not one: %s: %s" % (type(e).__name__, e)
                return
            try:
                joints = frame_joints(self.reader.joints(raw))
            except Exception:  # pylint: disable=broad-except
                joints = None
            self.producer.frame(t, bodies, joints or None)


#
# What a run keeps
#


def _inside(name):
    """'name' as a path relative to the world's directory, or None where it is no path inside it."""
    if not name or re.match(r"^[A-Za-z][A-Za-z0-9+.-]*://", name):
        return None
    relative = os.path.normpath(name)
    if os.path.isabs(relative) or relative in (os.curdir, os.pardir) or relative.startswith(os.pardir + os.sep):
        return None
    return relative


def referenced(text):
    """The files a world names beside it, each by its path relative to its directory, once, in order: its meshes."""
    found = []
    for match in MESH_URL.finditer(text):
        relative = _inside(match.group(1))
        if relative is not None and relative not in found:
            found.append(relative)
    return found


def _link_on_the_way(base, relative):
    """The first part of 'relative' below 'base' that is a link, relative to 'base'; None where none is."""
    path = base
    walked = []
    for part in relative.split(os.sep):
        path = os.path.join(path, part)
        walked.append(part)
        if os.path.islink(path):
            return os.path.join(*walked)
    return None


def record_of(request):
    """PartCAD's record of this run ('record.Record'), or None where it asked for none or has no record writer."""
    if not isinstance(request, dict) or not request.get("record"):
        return None
    try:
        import record
    except ImportError:
        return None
    kept = record.Record(request)
    return kept if kept else None


def run_world_of(scene_file):
    """Where a run keeps the world it ran, beside the one exported: '<scene>.run.wbt'."""
    stem = os.path.splitext(os.path.abspath(scene_file))[0]
    return stem + RUN_WORLD_SUFFIX


def log_of(scene_file):
    """Where a run keeps what Webots wrote, beside the world exported: '<scene>.webots.log'."""
    stem = os.path.splitext(os.path.abspath(scene_file))[0]
    return stem + LOG_SUFFIX


def keep(request, scene_file, names, timestep, gravity, warnings):
    """Keep the world Webots ran and what it wrote in PartCAD's record of the run; the types kept, sorted.

    'wbt' is the world as it ran, beside the one exported ('run_world_of'):
    the step and the gravity the run used written in ('ran_world'), its
    meshes named as the exporter named them, so that it opens in Webots beside
    them as it is, and without the supervisor that read the run, whose
    controller is this plugin's -- with every mesh it names and the sidecar of
    PartCAD's names. The world exported stays as the exporter wrote it. 'log'
    is what Webots wrote while it ran ('log_of'), where the run kept it. A file
    reached through a link is not kept, and is said; nothing here fails a run
    that has already happened.
    """
    kept = record_of(request)
    if kept is None:
        return []
    try:
        with open(scene_file, encoding="utf-8") as f:
            text, _rotation = ran_world(f.read(), names, timestep, gravity)
        world = run_world_of(scene_file)
        with open(world, "w", encoding="utf-8") as f:
            f.write(text)
        kept.keep(KEPT_WORLD, world)
        base = os.path.dirname(os.path.abspath(scene_file))
        found = referenced(text)
        import naming

        found.append(os.path.relpath(naming.sidecar_path(scene_file), base))
        for relative in found:
            link = _link_on_the_way(base, relative)
            if link is not None:
                warnings.append(
                    "'%s' is not kept for 'pc qual sim export': %s is a link, which a record does not keep"
                    % (relative.replace(os.sep, "/"), link.replace(os.sep, "/"))
                )
                continue
            if os.path.isfile(os.path.join(base, relative)):
                kept.keep(KEPT_WORLD, os.path.join(base, relative))
        if os.path.isfile(log_of(scene_file)):
            kept.keep(KEPT_LOG, log_of(scene_file))
        kept.write()
    except Exception as e:  # pylint: disable=broad-except
        warnings.append("what the run used could not be kept for 'pc qual sim export': %s: %s" % (type(e).__name__, e))
        return []
    return sorted(kept.kept)


#
# The run
#


def process(path, request):
    started = time.monotonic()
    scene_file = request["scene_file"]
    names = read_names(scene_file)
    duration, timestep, step_ms, steps, samples = run_parameters(request, names.webots.get("timestep"))
    deadline, budget = deadline_of(request, started)
    launcher = find_webots()
    if launcher is None:
        raise WebotsMissing(NO_WEBOTS)
    gravity = gravity_override(request)
    effective_gravity = gravity if gravity is not None else (names.webots.get("gravity") or [0.0, 0.0, -9.81])
    loads = request.get("loads", True) is not False

    with open(scene_file, encoding="utf-8") as f:
        text, rotation = prepare_world(f.read(), os.path.dirname(os.path.abspath(scene_file)), names, timestep, gravity)

    producer = feed_producer(request)
    poses_feed = None
    scratch = tempfile.mkdtemp(prefix="partcad-webots-")
    run = None
    try:
        worlds = os.path.join(scratch, "worlds")
        controller = os.path.join(scratch, "controllers", SUPERVISOR)
        home = os.path.join(scratch, "home")
        for directory in (worlds, controller, home, os.path.join(scratch, "tmp")):
            os.makedirs(directory)
        world = os.path.join(worlds, "scene.wbt")
        with open(world, "w", encoding="utf-8") as f:
            f.write(text)
        shutil.copy(os.path.join(os.path.dirname(os.path.abspath(__file__)), SUPERVISOR + ".py"), controller)
        result_file = os.path.join(scratch, "result.json")
        video = request.get("video")
        frames = []
        if video:
            import snapshot_raster

            frames = snapshot_raster.frame_times(duration, video.get("fps") or snapshot_raster.DEFAULT_FPS)
        static = [_path(entry) for entry in names.bodies.values() if entry.get("static")]
        plan = {
            "output": result_file,
            "bodies": sorted({_path(entry) for entry in names.bodies.values()}),
            "static": static,
            "joints": sorted(
                {_path(entry) for entry in names.joints.values() if entry.get("kind") in ("hinge", "slider")}
            ),
            "duration": duration,
            "step_ms": step_ms,
            "readings": schedule(duration, step_ms, samples),
            "frames": frames,
            # The supervisor's own deadline, on the wall clock, which it
            # shares with this process: it stops a little before this script
            # gives up on it, so that what it says is how far it got.
            "deadline": time.time() + max(1.0, deadline - time.monotonic() - 2.0),
        }
        # The poses a PartCAD that draws the run itself asks for instead of
        # pictures: streamed by the supervisor at the feed's rate, read here
        # while Webots runs ('PosesFeed').
        if producer is not None:
            producer.manifest(
                sorted(names.bodies),
                added_to_scene(names),
                timestep=float(timestep),
                gravity=[float(v) for v in effective_gravity],
                duration=float(duration),
            )
            plan["stream"] = os.path.join(scratch, FRAME_STREAM)
            plan["stream_rate"] = producer.rate
            poses_feed = PosesFeed(producer, plan["stream"], names, rotation, effective_gravity)
        with open(os.path.join(controller, "plan.json"), "w", encoding="utf-8") as f:
            json.dump(plan, f)

        environment = dict(os.environ)
        environment["HOME"] = home
        environment["WEBOTS_TMPDIR"] = os.path.join(scratch, "tmp")
        # Webots starts a Python controller with the 'python3' on PATH; the one
        # this runs on will do, and is there.
        environment["PATH"] = os.path.dirname(sys.executable) + os.pathsep + environment.get("PATH", "")
        command = command_of(launcher, world, free_port(), environment)
        startup = request.get("startup_timeout")
        try:
            startup = float(startup) if startup is not None else STARTUP_TIMEOUT
        except (TypeError, ValueError):
            startup = STARTUP_TIMEOUT
        run = Run(command, scratch, environment, os.path.join(scratch, "webots.log"))
        try:
            wait(
                run,
                result_file,
                deadline,
                time.monotonic() + startup,
                result_file + ".started",
                poll=poses_feed.take if poses_feed is not None else None,
            )
        except OutOfTime:
            raise OutOfTime(
                "Webots did not finish %g s of simulated time within the run's budget of %g s, and was stopped so "
                "that the run could say so. Give it longer with 'timeout' in the simulation's 'params:', or "
                "shorten 'duration'. Webots said: %s" % (duration, budget, " | ".join(run.said()) or "nothing")
            )
        said = run.said(200)
        with open(result_file, encoding="utf-8") as f:
            raw = json.load(f)
    finally:
        if run is not None:
            run.stop()
        if poses_feed is not None:
            # What the supervisor streamed after the last look, and what it
            # handed over of a run that failed halfway.
            poses_feed.take()
        if run is not None and request.get("record"):
            # What Webots wrote, beside the world, for the record ('keep').
            try:
                shutil.copyfile(run.log, log_of(scene_file))
            except OSError:
                pass
        shutil.rmtree(scratch, ignore_errors=True)

    status = raw.get("status")
    if status == "out_of_time":
        raise OutOfTime(
            "Webots reached %g s of the %g s asked for in the run's budget of %g s, and the run was stopped so that "
            "it could say so. Give it longer with 'timeout' in the simulation's 'params:', or shorten 'duration'"
            % (raw.get("reached") or 0.0, duration, budget)
        )
    if status == "diverged":
        raise Exception("Webots' simulation diverged: %s. A smaller 'timestep' is the usual remedy" % raw.get("error"))
    if status != "done":
        raise Exception("The Webots supervisor failed: %s" % (raw.get("error") or status))

    warnings = []
    reader = Reader(names, rotation, effective_gravity, loads)
    readings = raw.get("readings") or []
    if len(readings) < 2:
        raise Exception("The Webots supervisor reported %d readings, and a run needs two" % len(readings))
    before = reader.reading(readings[0], raw.get("first_step"))
    after = reader.reading(readings[-1])
    trace = [reader.reading(r) for r in readings[1:-1]]
    warnings.extend(reader.warnings)
    if loads:
        warnings.append(
            "each body's 'loads' are its weight alone: Webots gives a supervisor no joint, weld or contact forces, "
            "so a body's loads do not add up to its mass times its acceleration"
        )
    for line in said:
        if line.startswith("WARNING:") or line.startswith("ERROR:"):
            message = "Webots said: %s" % line.split(":", 1)[1].strip()
            if message not in warnings:
                warnings.append(message)

    result = {
        "success": True,
        "before": before,
        "after": after,
        "simulator": "webots",
        "version": webots_version(launcher),
        "duration": duration,
        "timestep": timestep,
        "steps": steps,
        "gravity": list(effective_gravity),
        "units": "mm",
    }
    if trace:
        result["samples"] = trace
    if loads and names.parts:
        result["parts"] = names.parts
    inverse = webots_common.conjugate(rotation)
    drawn = take_snapshots(
        path, request.get("snapshot"), scene_file, names, readings[0], readings[-1], inverse, warnings
    )
    if drawn:
        result["snapshots"] = drawn
    if request.get("video"):
        recorded = record_video(
            path, request["video"], scene_file, names, raw.get("frames") or [], inverse, deadline, warnings
        )
        if recorded:
            result["video"] = recorded
    if poses_feed is not None and poses_feed.problem:
        warnings.append(poses_feed.problem)
    # The world Webots ran and what it wrote, kept for 'pc qual sim export'.
    keep(request, scene_file, names, timestep, gravity, warnings)
    if warnings:
        result["warnings"] = warnings
    return result
