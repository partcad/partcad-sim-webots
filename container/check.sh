#!/usr/bin/env bash
#
# What PartCAD's `docker` sandbox does with the image, and the three things the
# plugin needs of it: a Python that can make a virtual environment, a Webots on
# PATH, and that Webots running a world headless under `xvfb-run` -- its
# physics stepping a body and a supervisor reading where the body is, which is
# all a run reads.
#
# One script, run by every job that builds the image. The world is run here
# because a Webots that starts can still fail to step one on a platform.
#
# Usage: container/check.sh <image>
set -euo pipefail
docker run --rm --entrypoint bash "$1" -c '
  set -e
  python3 -m venv /tmp/sandbox
  /tmp/sandbox/bin/pip --version
  cat "$WEBOTS_HOME/resources/version.txt"; echo
  mkdir -p /tmp/fall/worlds /tmp/fall/controllers/probe
  cat > /tmp/fall/worlds/fall.wbt <<WORLD
#VRML_SIM R2027a utf8
WorldInfo { basicTimeStep 1 physicsDisableTime 0 }
Robot { name "probe" supervisor TRUE controller "probe" }
DEF BOX Solid { translation 0 0 1 boundingObject Box { size 0.1 0.1 0.1 } physics Physics { density -1 mass 1 } }
WORLD
  cat > /tmp/fall/controllers/probe/probe.py <<PROBE
from controller import Supervisor
s = Supervisor()
box = s.getFromDef("BOX")
while s.getTime() < 0.1 - 1e-9:
    s.step(1)
open("/tmp/fall/z", "w").write(repr(box.getPosition()[2]))
s.simulationQuit(0)
PROBE
  timeout 120 xvfb-run -a webots --batch --mode=fast --no-rendering --stdout --stderr --minimize /tmp/fall/worlds/fall.wbt > /tmp/fall/log 2>&1 || true
  python3 - <<READ
z = float(open("/tmp/fall/z").read())
print("the box fell to %.4f m in 0.1 s" % z)
assert abs((1.0 - z) - 0.0495405) < 1e-4, "the box did not fall as it should: %r" % z
READ
'
