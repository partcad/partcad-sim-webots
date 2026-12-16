# The image the Webots simulation runs in when the machine has no Webots of its
# own -- `dockerImage` on the `simulation:` entry in `partcad.yaml`.
#
# Cyberbotics' own image of Webots R2027a on Ubuntu 26.04, plus the one thing it
# lacks to be a PartCAD sandbox: a Python that can make a virtual environment.
# PartCAD's `docker` sandbox builds an environment inside the image it is given
# with `python3 -m venv`, and Ubuntu ships the `ensurepip` that needs as a
# package of its own (`python3-venv`), which the Webots image does not install.
# It has the rest: Webots under /usr/local/webots with `webots` on PATH and
# WEBOTS_HOME set, and the virtual X server (`xvfb-run`) Webots needs to start
# with nothing rendered, which `simulate_webots.py` runs it under.
#
# Built for linux/amd64 only, because Cyberbotics publishes Webots for amd64
# alone (see `.github/workflows/image.yml`).
FROM cyberbotics/webots:R2027a-ubuntu26.04

RUN apt-get update \
    && apt-get install -y --no-install-recommends python3-venv \
    && rm -rf /var/lib/apt/lists/*

LABEL org.opencontainers.image.source="https://github.com/partcad/partcad-sim-webots"
LABEL org.opencontainers.image.description="Webots R2027a, for running PartCAD's Webots simulation plugin in a sandbox"
