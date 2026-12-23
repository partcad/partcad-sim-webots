#
# PartCAD, 2026
#
# Licensed under Apache License, Version 2.0.
#
"""The supervisor a Webots run of this package steps its world with (see 'simulate_webots.py').

Webots starts this as the controller of a supervisor robot the run adds to the
world. It reads what to record from 'plan.json' beside it, steps the world,
and writes what Webots said about every body and joint at each instant asked
for into the file the plan names -- raw, in Webots' own frame and units: a
body's origin 'p' (m), its orientation 'o' (the nine numbers of a rotation
matrix, row by row), its centre of mass 'c' (m) and its velocity 'v' (the
centre of mass's in m/s, then the angular one in rad/s, both about the world's
axes), and a hinge's or a slider's 'position' (rad or m). Turning that into
PartCAD's readings is 'simulate_webots.py''s, which can be tested without a
Webots; this is kept to what only a supervisor can do.

Where the plan names a 'stream', it also writes where every body and joint is
at the plan's 'stream_rate' -- one line of JSON a frame, each written whole and
flushed as Webots steps -- which 'simulate_webots.py' reads while the run goes
on and hands PartCAD as the run's poses feed.

It imports nothing but Webots' controller library and the standard library: it
runs on whatever Python Webots starts, which is not the sandbox's.

**It always quits Webots.** A Webots in batch mode whose controller has died
runs on with nothing stepping it, for ever. So every way out of this -- the end
of the run, a wall-clock deadline, a state that is not a number, an exception
-- writes what it has and asks Webots to quit.
"""

import json
import math
import os
import sys
import time
import traceback

from controller import Supervisor  # noqa: E402  -- Webots' own, on the path Webots starts this with


def finite(values):
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


class Stream:
    """Where every body and joint is, a line of JSON a frame at 'rate' frames a simulated second, into 'path'.

    A frame is due as a video's frame or a feed's is, at k / rate from nought,
    and is the first step at or past its instant; a step that passes two
    instants writes one frame, and the next step the next. Each line is flushed
    as it is written, so that the run's reader takes it while Webots goes on
    stepping. Nothing here can stop the run: a file that cannot be written
    stops the stream.
    """

    SLACK = 1e-9

    def __init__(self, path, rate):
        self.file = None
        self.count = 0
        try:
            self.rate = float(rate or 0.0)
        except (TypeError, ValueError):
            self.rate = 0.0
        if path and self.rate > 0:
            try:
                self.file = open(path, "a", encoding="utf-8")
            except OSError:
                self.file = None

    def write(self, t, state, positions):
        if self.file is None or t < self.count / self.rate - self.SLACK:
            return
        try:
            self.file.write(json.dumps({"time": t, "bodies": state(False), "joints": positions()}) + "\n")
            self.file.flush()
            self.count += 1
        except (OSError, ValueError, TypeError):
            self.close()

    def close(self):
        if self.file is not None:
            try:
                self.file.close()
            except OSError:
                pass
            self.file = None


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    plan_file = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "plan.json")
    with open(plan_file, encoding="utf-8") as f:
        plan = json.load(f)
    output = plan["output"]
    result = {"readings": [], "frames": [], "status": "running"}
    supervisor = Supervisor()
    # That Webots has loaded the world and started this: what the run waits
    # for before its startup timeout, rather than for the end of the run.
    with open(output + ".started", "w", encoding="utf-8") as f:
        f.write("started\n")

    stream = Stream(plan.get("stream"), plan.get("stream_rate"))

    def finish(status, **extra):
        stream.close()
        result["status"] = status
        result.update(extra)
        result["time"] = supervisor.getTime()
        temporary = output + ".partial"
        with open(temporary, "w", encoding="utf-8") as f:
            json.dump(result, f)
        os.replace(temporary, output)
        supervisor.simulationQuit(0 if status == "done" else 1)
        # Webots ends the controller once it has quit, and sees the request at
        # the next step: a step of nought advances nothing, so it is a step of
        # the world's own, until Webots says it is over.
        quantum = max(1, int(math.ceil(supervisor.getBasicTimeStep())))
        for _ in range(1000):
            if supervisor.step(quantum) == -1:
                break

    try:
        bodies = {}
        for name in plan["bodies"]:
            node = supervisor.getFromDef(name)
            if node is None:
                return finish("error", error="the world has no Solid called '%s'" % name)
            bodies[name] = node
        joints = {}
        for name in plan["joints"]:
            node = supervisor.getFromDef(name)
            parameters = node.getField("jointParameters").getSFNode() if node is not None else None
            if parameters is None:
                return finish("error", error="the world has no joint called '%s'" % name)
            joints[name] = parameters.getField("position")
        static = set(plan.get("static") or [])
        step = int(plan["step_ms"])
        duration = float(plan["duration"])
        deadline = float(plan["deadline"])
        due = [float(t) for t in plan["readings"]]
        frames = [float(t) for t in plan.get("frames") or []]
        slack = 1e-9

        def velocities():
            return {name: [0.0] * 6 if name in static else list(node.getVelocity()) for name, node in bodies.items()}

        def state(full):
            said = {}
            for name, node in bodies.items():
                entry = {"p": list(node.getPosition()), "o": list(node.getOrientation())}
                if full:
                    entry["v"] = [0.0] * 6 if name in static else list(node.getVelocity())
                    entry["c"] = list(node.getCenterOfMass()) if name not in static else entry["p"]
                said[name] = entry
            return said

        def check(said):
            for name, entry in said.items():
                if not finite(entry["p"]) or not finite(entry["o"]):
                    return name
            return None

        def read(previous, previous_time):
            said = state(True)
            reading = {
                "time": supervisor.getTime(),
                "bodies": said,
                "joints": {name: field.getSFFloat() for name, field in joints.items()},
            }
            if previous is not None:
                reading["previous"] = previous
                reading["previous_time"] = previous_time
            return reading

        # The world as it was loaded: every joint at its start, every body
        # where the scene put it, at rest.
        first = read(None, None)
        bad = check(first["bodies"])
        if bad is not None:
            return finish("diverged", error="the world loaded with '%s' at a position that is not a number" % bad)
        result["readings"].append(first)
        due = [t for t in due if t > slack]
        if frames and frames[0] <= slack:
            result["frames"].append({"time": 0.0, "bodies": state(False)})
            frames = frames[1:]

        def positions():
            return {name: field.getSFFloat() for name, field in joints.items()}

        stream.write(supervisor.getTime(), state, positions)
        # The step after the first reading is what its accelerations are read
        # over, forwards: there is no step before it.
        first_step = True
        while supervisor.getTime() < duration - slack:
            now = supervisor.getTime()
            previous = None
            if due and now + step / 1000.0 >= due[0] - slack:
                previous = velocities()
            if supervisor.step(step) == -1:
                return finish("error", error="Webots ended the run at t = %g s, before it was over" % now)
            if first_step:
                result["first_step"] = {"time": supervisor.getTime(), "velocities": velocities()}
                first_step = False
            t = supervisor.getTime()
            stream.write(t, state, positions)
            if frames and t >= frames[0] - slack:
                said = state(False)
                while frames and t >= frames[0] - slack:
                    result["frames"].append({"time": frames.pop(0), "at": t, "bodies": said})
            if due and t >= due[0] - slack:
                reading = read(previous, now)
                bad = check(reading["bodies"])
                if bad is not None:
                    return finish("diverged", error="'%s' is at a position that is not a number at t = %g s" % (bad, t))
                result["readings"].append(reading)
                while due and t >= due[0] - slack:
                    due.pop(0)
            if time.time() > deadline:
                return finish("out_of_time", reached=t)
        return finish("done")
    except Exception:  # pylint: disable=broad-except
        return finish("error", error=traceback.format_exc())


if __name__ == "__main__":
    main()
