"""OMPL RRT-Connect, followed by a fully checked direct shortcut on this clear-scene fixture."""

import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from ompl import base as ob, geometric as og, util as ou

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "robot"))
from arm_model import Model
from preparation_geometry import Envelope
from preparation_kinematics import validate


def solve(seed, output):
    ou.RNG.setSeed(seed)
    model = Model(output / "model.urdf")
    env = Envelope(model)
    template = json.loads(Path(__file__).with_name("fixture.json").read_text())[
        "template"
    ]
    assert model.id == template["model_id"]
    limits = dict(template["preparation_preview"]["limits"], forward=float("inf"))

    def valid(rows):
        try:
            validate(model, env, np.asarray(rows), limits)
            return True
        except ValueError:
            return False

    t = time.perf_counter()
    space = ob.RealVectorStateSpace(14)
    bounds = ob.RealVectorBounds(14)
    for i, (low, high) in enumerate(model.limits):
        bounds.setLow(i, low)
        bounds.setHigh(i, high)
    space.setBounds(bounds)
    setup = og.SimpleSetup(space)
    setup.setStateValidityChecker(lambda q: valid([[q[i] for i in range(14)]]))
    setup.getSpaceInformation().setStateValidityCheckingResolution(0.002)
    ends = []
    for name in ("start", "target"):
        state = space.allocState()
        for i, value in enumerate(template[name]):
            state[i] = value
        ends.append(state)
    setup.setStartAndGoalStates(*ends)
    planner = og.RRTConnect(setup.getSpaceInformation())
    planner.setRange(0.5)
    setup.setPlanner(planner)
    setup.solve(5.0)
    found = setup.haveExactSolutionPath()
    result = dict(seed=seed, exact=found, search_s=time.perf_counter() - t)
    if found:
        path = setup.getSolutionPath()
        states = np.array([[state[i] for i in range(14)] for state in path.getStates()])
        result.update(
            raw_waypoints=len(states), raw_length=path.length(), points=states.tolist()
        )
        t = time.perf_counter()
        shortcut = valid(np.linspace(states[0], states[-1], 513))
        assert np.allclose(states[0], template["start"], rtol=0, atol=1e-12)
        assert np.allclose(states[-1], template["target"], rtol=0, atol=1e-12)
        result.update(shortcut_direct=shortcut, shortcut_s=time.perf_counter() - t)
    (output / f"seed-{seed:02}.json").write_text(json.dumps(result))
    return result


if __name__ == "__main__":
    output = Path(sys.argv[1])
    if len(sys.argv) > 2:
        print(solve(int(sys.argv[2]), output), flush=True)
    else:
        for seed in range(1, 31):
            subprocess.run(
                [sys.executable, __file__, str(output), str(seed)], check=True
            )
