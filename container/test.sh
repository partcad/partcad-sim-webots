#!/usr/bin/env bash
#
# This package's tests, run in the image the simulation runs in -- the only
# place their real-Webots half runs: every test that starts a Webots is skipped
# where there is none, and a CI runner has none.
#
# One script, run by the `webots` job of `test.yml` against the published
# image, and by `image.yml` against every image it builds. Run it by hand the
# same way, from the root of a checkout:
#
#     container/test.sh ghcr.io/partcad/partcad-sim-webots:latest
#     container/test.sh ghcr.io/partcad/partcad-sim-webots:latest test_webots_live.py -k pendulum
#
# The environment is the one the `pytest` job of `test.yml` installs, with
# PartCAD from its `devel` branch for the reason that file's header gives. The
# checkout is mounted read-only, so that nothing a run writes outlives it.
#
# It fails if any test was skipped for want of a Webots: an image whose Webots
# this plugin cannot find would otherwise skip the very tests it is run for,
# and pass.
#
# Usage: container/test.sh <image> [pytest arguments]
set -euo pipefail
image="$1"
shift
docker run --rm -v "$PWD:/w:ro" -w /w -e PYTHONDONTWRITEBYTECODE=1 --entrypoint bash "$image" -c '
  set -euo pipefail
  # PartCAD is installed from its git branch, and Cyberbotics'"'"' image has no git:
  # nothing a run needs, so it is added here rather than to the image.
  if ! command -v git >/dev/null; then
    apt-get update -qq && apt-get install -y -qq --no-install-recommends git ca-certificates >/dev/null
  fi
  python3 -m venv /tmp/v
  /tmp/v/bin/pip install -q --upgrade pip
  /tmp/v/bin/pip install -q pytest numpy "imageio-ffmpeg>=0.5,<1" cadquery-ocp-novtk==7.9.3.1.1 \
    "partcad @ git+https://github.com/partcad/partcad@devel"
  status=0
  /tmp/v/bin/python -m pytest -v -rs -p no:cacheprovider -o faulthandler_timeout=600 "$@" \
    | tee /tmp/pytest.log || status=$?
  if grep -q "no Webots here" /tmp/pytest.log; then
    echo "::error::tests that need a Webots were skipped in $0: this image has none this plugin can find"
    exit 1
  fi
  exit "$status"
' "$image" "$@"
