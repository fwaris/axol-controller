# MathNet arm translation trial

The desktop offers **Use MathNet IK** for hand translations. F# uses the same
bounded Jacobian/SVD solver and quintic timing tested in the official Axol simulator.
The installed Python adapter still owns all motor access and SDK watchdogs.

## First supervised movement

1. Run `scripts/Start-Controller.ps1` without `-Simulation`, then **Connect**.
2. Select **Use MathNet IK** before planning. Connect leaves wheels and arms disabled.
3. Check the workspace, confirm supervision, and press **Enable Arms / Hold**.
   Wheel **Arm** is unnecessary for arm control; the base must remain stationary.
4. Request `raise left hand 1 cm`, press **Ask Cosmos**, then **Apply proposal**.
5. Wait for a **MathNet** plan preview. Check the hand delta, joint targets, duration,
   and any sensor boundary projection. Applying a proposal does not start motion.
6. Press **Start reviewed plan** while the app is active and supervise the small lift.
   **Space** or **Stop / Hold Arms** stops movement and retains holding torque.
7. If the first movement is satisfactory, plan the larger 2-inch movement from the
   new measured pose. Disconnect ends the managed session and restores the service.

Selecting text or switching windows during movement stops it; a stopped plan cannot
resume. Planning, review, and movement lock the planner selector to avoid confusing
the chosen solver with the solver that produced the reviewed plan.

## Architecture and validation

`FsIK` contains pure geometry, bounded IK, Cartesian waypoint generation,
and conservative trajectory timing. `Axol.MathNetPlanner` is a pure stdin/stdout JSON
worker with no motor, SSH, or UI dependencies. The build publishes a self-contained
Linux ARM64 executable, embedded into `Axol.Client` and uploaded to the existing
adapter directory on Connect. No Jetson .NET install or SDK upgrade is required.

Python checks the installed URDF hash, start pose, joint ordering and bounds, fixed
opposite arm, 120 Hz sampling, 0.1 rad/s joint speed, 0.2 rad/s² acceleration, and
0.02 m/s tip speed. Hand translation is checked independently within 0.1 mm of the
requested line/endpoint and 0.1° of the starting orientation. Existing SDK collision
floors and cross-arm checks remain required. No external obstacle model is included.

Only measured encoder readings receive the previously approved 0.2° boundary
allowance; commanded joint targets remain inside the URDF limits. The preview reports
any projection. Joint steps, saved poses, and hold plans continue using the existing
planner. MathNet has no automatic fallback that could silently change solvers.

The adapter starts planning in its own process group on Linux. Stop, disconnect,
timeout, or cancellation terminates the Python worker and mathematical descendants.
Heavy calculations remain outside the motor target loop and its reserved CPU cores.

## Checks

```powershell
dotnet test Axol.slnx -c Release
.venv/Scripts/python.exe -m unittest discover -s robot/tests -v
```

`test_mathnet.py` invokes the actual F# worker and independently rejects malformed
paths, wrong starts, opposite-arm movement, illegal joints, excess speed/acceleration,
wrong endpoints, and unsupported planner/action combinations. Controller tests check
that selecting MathNet grants no authority and applying sends only a plan command.

Numerical success and simulator command echo do not validate physical tracking,
payload behavior, or stopping distance. Those require the supervised hardware trial.
