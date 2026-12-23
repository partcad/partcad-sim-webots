# partcad-sim-webots

The [Webots](https://cyberbotics.com/) plugin for [PartCAD](https://github.com/partcad/partcad): it writes a PartCAD
scene or assembly as a Webots world (`.wbt`), and runs it, so that a part, an assembly or a scene can state what it is
supposed to do -- stand, swing, slide off, float -- and have `pc qual test` check it.

It reports in the vocabulary [partcad-sim-mujoco](https://github.com/partcad/partcad-sim-mujoco) and
[partcad-sim-gazebo](https://github.com/partcad/partcad-sim-gazebo) report in, so one `validation:` reads all three.

| Entry | Name | What it is |
| --- | --- | --- |
| `export:` | `sim-webots:wbt` | a `.wbt` world and the meshes it references |
| `simulation:` | `sim-webots:webots` | a run in Webots, `before`, `after` and `samples` |
| `open:` | `webots` | `pc ide open --with webots world.wbt` |

There is no `import:`: reading a world means expanding Webots' PROTO nodes, which only Webots does completely.

## Using it

```yaml
dependencies:
  sim-webots:
    type: git
    url: https://github.com/partcad/partcad-sim-webots.git

scenes:
  stack:
    type: assy
    qual:
      sim:
        stands:
          path: sim-webots:webots
          offset: [[0, 0, 10], [0, 0, 1], 0]
          validation: |
            max(
                abs(after["bodies"][name]["pos"][2] - before["bodies"][name]["pos"][2])
                for name in before["bodies"]
            ) < 2.0
```

```shell
pc qual test --simulation -S stack                                   # run it and check the validation
pc qual test --simulation --plugin //pub/feature/simulate/webots:webots -a pendulum   # another engine's declaration, in Webots
pc export -t sim-webots:wbt -S stack                                 # the world, to open in Webots
```

Parameters a `qual: sim:` entry can pass in `params:`: `duration` (s, default 10), `timestep` (s, default the
world's 1 ms; a whole number of milliseconds, or one that divides a millisecond), `samples` (default 0), `gravity`
(m/s^2, over the scene's), `loads` (default true), `timeout` (s, PartCAD's to work out unless stated) and
`startup_timeout` (s, default 120).

## What a run reports

`before` and `after` each carry `time`, `bodies` and `joints`, and `samples` the same at evenly spaced instants:

| Key | Content |
| --- | --- |
| `bodies.<name>.pos` | the body's frame, mm, in the scene's frame |
| `bodies.<name>.quat` | its orientation, `w x y z`, in the scene's frame |
| `bodies.<name>.mass`, `com` | kg; its centre of mass, mm |
| `bodies.<name>.acc`, `angvel`, `angacc` | m/s^2 (the centre of mass's acceleration over the last step), deg/s, deg/s^2 |
| `bodies.<name>.loads` | its weight, and the fluid's lift on it -- see [Loads](#loads) |
| `joints.<name>` | `type`, `pos`, `vel` (and `quat` for a ball or a free body), under PartCAD's name, from PartCAD's zero |

Names are PartCAD's: the exporter writes a sidecar, `<world>.names.json`, saying which DEF each body and joint became,
and the run reports under PartCAD's names by reading it, through PartCAD's own `kinematics.reading`.

## How a scene is written

**Bodies** are PartCAD's body rule (`kinematics.bodies()`): every body one Webots `Solid`; a body nothing holds at the
top of the world, a body a joint holds as that joint's `endPoint`. A body welded to the world -- a scene element marked
`fixed: true` -- is a `Solid` with no `Physics`, which Webots does not move, and a joint to it is a joint to the world.
A `Solid`'s `Physics` is the body's mass, centre of mass and inertia as PartCAD combined them (Webots takes the inertia
about the centre of mass, in the body's axes, which a pendulum's period confirms).

**Joints** are Webots' own, by what `kinematics.classify()` says each is:

| PartCAD | Webots |
| --- | --- |
| `revolute` | `HingeJoint` |
| `prismatic` | `SliderJoint` |
| `ball` | `BallJoint` |
| `floating` | a free `Solid` of its own, read against the body it was connected to |
| `cylindrical`, `screw`, `universal`, `planar`, `composite` | **refused**, naming every one at once and the ways on |

Webots has no cylindrical, screw, planar or composite joint. It has a `Hinge2Joint` for two crossing turns, but it
will not join a body welded to the world ("Hinge2Joint nodes can only connect Solid nodes that have a Physics node"),
which is where a universal joint usually is, so a universal joint is refused rather than written for some assemblies
and not others. The refusal points at MuJoCo, which writes every type, and Gazebo, which writes a screw and a universal
joint -- or at modelling the body the joint stands for -- rather than writing links of a mass nobody measured.

**Where a joint starts.** Webots states it: a joint's `position` is its value as the world loads, and Webots reads the
`endPoint`'s written pose as the joint's state then. So a hinge and a slider keep PartCAD's zero -- `position` is the
`toParams` start and `minStop`/`maxStop` are PartCAD's bounds -- as an MJCF hinge does with `ref`. (Checked: a bar
written level with `position` pi/2 swings down; written hanging with `position` pi/2 it hangs.) A `BallJoint` has no
such field, so a ball is written where it starts and read back through its joint map (re-zeroed, as in SDFormat).

**Bounds.** A bound open on one side is written a billion radians or metres away (`minStop` and `maxStop` equal means
no stops at all). Webots applies no hinge stop at half a turn or more either way ("'minStop' must be greater than -pi
to be effective"), so a hinge bound of 180 degrees or more is written open, and the export says so. A ball's cone
(`limits: {upper: a}`) is not written: a `BallJoint` bounds each of three axes, which is a box and not a cone -- so the
`cone` example has no Webots run.

**Gravity.** Webots' gravity is one magnitude along its down axis. A scene's gravity may lean -- 15 degrees in the
`tilted` scene of PartCAD's examples -- so everything in the world, the ground included, is written inside one `Pose`
(`PARTCAD_WORLD`) turned so that the scene's gravity points down Webots' -Z. Nothing moves relative to anything else,
and every reading is turned back into the scene's frame. A run handed a `gravity` of its own turns the `Pose` again.

**Names.** Every DEF is PartCAD's name where a DEF can be that: letters, digits and `_`, not beginning with a digit,
not a VRML keyword, unique in the world. Bodies and joints share one namespace; what this package names itself
(`PARTCAD_WORLD`, `PARTCAD_GROUND`) yields to a body of the same name.

## Modelling choices

**Step.** 1 ms (`WorldInfo` `basicTimeStep`), Gazebo's; Webots' own default, 32 ms, is far too coarse for a contact.
A supervisor steps in whole milliseconds, so readings come at most every millisecond, and a finer step is a whole
fraction of one (0.5 ms: two physics steps a reading). Semi-implicit Euler puts a free fall `g t dt / 2` ahead of the
closed form: 49.54 mm against 49.05 at 0.1 s, at 1 ms.

**Auto-disable is off.** Webots disables a body that has moved less than 1 cm/s for a second and freezes it there:
measured, a block creeping down a slope steeper than its friction holds stopped after 2.49 mm of the 22.5 mm it slides
in three seconds. Every world writes `physicsDisableTime 0`, under which the same block slides 22.44 mm.

**Friction** is a fact about a pair of materials in Webots (`ContactProperties`), not about a body, and Webots' own
default pair bounces half way back. So each body is given a contact material named after its coefficient -- what its
parts' material states as `mu`, 1.0 where it states none -- and every pair is written out at the **larger** of the two
coefficients, MuJoCo's rule, with **no bounce** (PartCAD states no restitution). The ground is 1.0, MuJoCo's default
plane, so a body on the ground meets it at no less than that: which is why two PTFE blocks (mu 0.04) slide apart in
the tilted world while the bottom one grips the floor, as the examples say. A body whose parts state different
coefficients is written at the largest, and the export says so. Contact softness is Webots' default (`softCFM` 0.001,
`softERP` 0.2), and the world's ODE settings are Webots' default (`CFM` 1e-5, `ERP` 0.2).

**Collision.** Webots collides with ODE, and ODE collides one triangle mesh with another badly: two 20 mm cubes written
as meshes and stacked fly 330 mm apart in half a second. So a part whose solid *is* a box, a sphere or a cylinder (its
volume that of the primitive of its size to a part in ten million, its faces the primitive's) is collided as Webots'
own `Box`, `Sphere` or `Cylinder`, which ODE collides well with everything; every other part collides as its triangle
mesh, which ODE collides well with the ground and with primitives and badly with another mesh, and the export names
the bodies where that can happen. What a body *looks* like is always its mesh. `primitives: false` collides every part
as its mesh. Two bodies joined by a joint do not collide with each other (Webots' rule).

**Medium.** A scene's `medium:` is a Webots `Fluid` -- a cube two kilometres a side about the scene, so the fluid fills
the world as MuJoCo's does: no surface -- and every body that moves is immersed in it. Webots lifts a body by the
weight of the fluid its bounding object displaces, at the centroid of what it displaces: Archimedes, measured exactly
(a 3 g, 20 mm float in fresh water rises 82.45 mm in 0.1 s against (rho V - m) g / m t^2 / 2 = 81.6 mm and the step's
0.82). It is **not dragged**: Webots' drag is per body, from coefficients a scene does not state and PartCAD has no
property for, so they are written as nought and the export says so. A body in water is lifted and never slowed: a float
rises 490 m in ten seconds, and a ballasted float that rights itself rocks on -- the `buoy` example's tilt runs between
5 and 60 degrees for the whole run, and its validation passes or fails on the phase it ends at.

## Loads

Webots gives a supervisor no joint, weld or contact forces. So each body's `loads` are its weight (`kind: gravity`, at
its centre of mass) and, in a fluid, its lift (`kind: buoyancy`, at its centre of buoyancy, from the volume PartCAD
measured), and a run says that they do not add up to the body's mass times its acceleration. `mass`, `com`, `acc`,
`angvel` and `angacc` are reported: the acceleration is the centre of mass's velocity over the last step (over the
first step, for `before`), from Webots' own velocities. `loads: false` reports poses alone.

## Where Webots comes from

There is no wheel that carries a Webots. A run finds it where Webots installs itself -- `webots` on PATH, under
`WEBOTS_HOME`, `/usr/local/webots`, `/snap/bin`, `/Applications/Webots.app` -- and in PartCAD's `docker` sandbox that is
this package's image, `ghcr.io/partcad/partcad-sim-webots` (`container/Dockerfile`): Cyberbotics'
`cyberbotics/webots:R2027a-ubuntu26.04` and the `python3-venv` a sandbox builds its environment with. Webots needs an X
server even with nothing rendered and has no offscreen platform, so on Linux it runs under `xvfb-run -a`.

## Isolated and bounded

Every run is a Webots of its own: its own copy of the world, its own home and temporary directory (`WEBOTS_TMPDIR`), its
own port (`--port`) and its own X server (`xvfb-run -a`). It is bounded by the wall-clock budget PartCAD hands it
(`timeout`), less a margin, which the supervisor watches -- so a run that is too slow says how far it got -- and which
the run enforces from outside, killing Webots' whole process group: a Webots in batch mode whose supervisor has died
runs on for ever. A Webots that has not started the supervisor within `startup_timeout` is reported as one that hung
while it started, with the end of what it wrote; a state that stops being a number ends the run as diverged.

## The poses PartCAD draws the run from

A PartCAD that draws a run itself (0.10.129 on, reading `feed: poses` on this package's declaration) asks for no
picture and no video. It asks instead for the run's *poses*: where every body is, at 25 frames a second of simulated
time, and each joint's position. The supervisor writes them as Webots steps, a line of JSON a frame, at the first step
at or past each frame's instant, into a file in the run's scratch directory (`Stream` in `partcad_supervisor.py`); this
plugin reads each line while Webots is still running and hands it to PartCAD's feed, frame by frame, under PartCAD's
names, in the scene's frame and in millimetres, each joint as its reading has it (`PosesFeed`). So PartCAD takes each
frame while the run goes on, and draws the run from any viewpoint, at any size, over any stretch of it, afterwards and
without running it again. Before the first frame, the feed's manifest names the bodies, says what the exporter added
to the scene - the ground, where it wrote one, and its light - and the step, the gravity and the length of the run.

With it, `pc qual sim render` draws the run from any `--view`, writes it as an animated glTF (`-t glb`), and `pc qual
sim export -t csv` writes its trajectory. A PartCAD from before asks for the pictures and the video, which this package
still draws (see "Pictures").

## What a run keeps

A run also keeps, for the next tool, in PartCAD's record of the run - the directory the world was exported into
(`keep`):

| type | what it is |
| --- | --- |
| `wbt` | `<scene>.run.wbt`, the world as Webots ran it - the step and the gravity the run used written in, without the supervisor that read the run, whose controller is this plugin's - beside the world exported, with every mesh it names and the sidecar of PartCAD's names (`<scene>.wbt.names.json`) |
| `log` | `<scene>.webots.log`, everything Webots wrote while it ran |

```shell
pc qual sim export -t wbt :pendulum      # pendulum.<simulation>.wbt/: the world as it ran, its meshes, its names
pc qual sim export -t log :pendulum      # what Webots wrote
```

So the `wbt` directory opens in Webots as it ran; the world exported stays as the exporter wrote it. A file reached
through a link is not kept, and the run says so in a warning. `keeps:` on the `simulation:` declaration says the same,
so any other type is refused before anything runs. The record is cached with the run, so exporting a run that has not
changed runs nothing.

## Pictures

The two snapshots and the video a PartCAD from before 0.10.129 asks for are drawn on the CPU by `snapshot_raster.py` -- the same file as in
partcad-sim-mujoco and partcad-sim-gazebo, kept identical -- from the meshes the exporter wrote and the poses the
supervisor recorded, since Webots' own renderer needs a GPU.

## Tests

```shell
pytest test_export_wbt.py test_simulate_webots.py test_feed.py         # no Webots needed
container/test.sh ghcr.io/partcad/partcad-sim-webots:latest              # everything, in a real Webots
container/check.sh ghcr.io/partcad/partcad-sim-webots:latest             # the image itself
```

`test_webots_live.py` exports the scenes of `tests/data` through PartCAD and runs them in Webots, held to closed forms:
the pendulum of PartCAD's `examples/feature_simulate_joints` (567.41 deg/s through the bottom after 0.26477 s), a free
fall, a block at rest, the tilted stacks, a float in water, and a run under a gravity of its own -- and the pendulum's
poses handed over at the feed's rate with the world it ran kept. `test_feed.py` checks the same feed and record against
a fake Webots that streams as the supervisor does, and the supervisor's stream against a stand-in for Webots' library.

Run against the examples in PartCAD's own tree with `pc qual test --simulation --plugin
//pub/feature/simulate/webots:webots`, every declaration of `feature_simulate_joints` whose joint Webots has passes its
own validation -- `pendulum`, `nudged`, `wound`, `door`, `incline`, `spherical`, `loose`, `locked` -- and `collar`, `nut`,
`hooke`, `hooke_across`, `wall` and `stage` are refused; `cone` fails, its bound unwritten. Of `feature_simulate`, `rests`,
`sinks`, `floats`, `falls`, `stands`, `falls` (unstable) and `slides_off` pass; `rights_itself` passes on the phase it ends at.

## Licence

Apache 2.0, as PartCAD. Webots itself is Apache 2.0 too.
