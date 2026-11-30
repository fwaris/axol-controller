# Coordinated cardboard-box lift (offline example)

Place the FsIK repository beside axol-controller for the model fixtures and local package feed. From axol-controller, build the Release controller to make the pinned FsIK and FsMotion assemblies available to the example:

```text
dotnet build src/Axol.Controller -c Release
```

From axol-controller, install `examples/box-lift/requirements.txt` in a Python
virtual environment, then generate and view the trajectory:

```text
dotnet fsi examples/box-lift/GenerateBox.fsx
python examples/box-lift/viewer.py
```

Open http://127.0.0.1:8004/. Generated `box-motion.json` is ignored by Git.
The JSON is a custom demonstration schema, not a robot command protocol.
It contains ordered joint names, 120 Hz samples, stage boundaries, and visual
box positions. The Python viewer has no SDK imports or motor connection.

The box is 22 × 40 × 20 cm, centered at (0.35, 0, 0.45) m. Both arms approach
opposite faces, lift together by 10 cm, lower, withdraw, and return. FsIK solves
bounded local Cartesian increments. FsMotion plans 14-joint approach/return
routes. A demo-specific shared quintic clock retimes the coordinated samples;
the production single-chain retimer is unchanged.

Recorded generation took 2.0–2.3 seconds. Replay lasts 139.5 seconds at 1×,
looping at 4× by default. The independent URDF/NumPy viewer checks every sample:
finite values, joint bounds, speed ≤0.1 rad/s, acceleration ≤0.2 rad/s² and
hand/contact alignment during lifting <0.5 mm. Observed maxima were 0.0800 rad/s,
0.1442 rad/s², 0.0261 m/s hand-tip speed and 0.028 mm contact error.

Simulation only: swept robot checks use an SDK-inspired home-calibrated profile
with cross-arm checks. Same-arm and selected mount pairs are excluded. The box
and support are visual objects, not collision obstacles. Grip friction, load,
torque, compliance, gravity, jaw closure and box contact are not simulated.
Real lifting needs object-aware collision/contact checks, grip/load validation,
and an independent robot-local trajectory executor with explicit review/Start.
