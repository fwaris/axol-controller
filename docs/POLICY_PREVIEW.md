# Legacy simulator-first policy protocol

The desktop now uses the [Task workspace](TASK_WORKSPACE.md), with embedded preview, complete trajectory review and optional continuous execution. This document describes the retained legacy half-second protocol and its original commissioning procedure.

The Windows app has a **FINE-TUNED COSMOS** panel. Each cycle is:

1. Explicitly initialize full arm/gripper hold.
2. Capture four fresh views and measured native state.
3. Predict 32 future targets with the local fine-tuned model.
4. Validate the complete prediction and form a slow, rest-to-rest geometric prefix lasting 0.5 seconds.
5. Open the kinematic simulator and play the entire segment (shown four times slower).
6. Check simulator playback in the app, confirm the unchanged live scene, and press **Run approved 0.5 s segment**.
7. Hold measured pose. Repeat automatically captures and previews the next segment; execution always needs a separate approval.

Playback completion cannot start the robot. The receipt binds the exact plan ID/digest and is consumed at Start. The robot also checks its model, connection generation, motion epoch, measured pose, live camera sources and observation age. Stop, changed settings, disconnect, stale feedback or rejected planning require another observation. Inference and collision planning stay off the realtime motor loop. No automatic home, release or resume is issued.

## First cup trial

Have an onsite supervisor able to stop the robot. Aim all four views at the work area first; the earlier wrist views were below the tabletop. Separate one empty cup from the stack, clear the bottle/plastic/pen from the working area, and mark a target about 10 cm away. Position the arms using the existing reviewed manual controls before initializing policy mode.

Measure the tabletop in the installed URDF robot-root frame: x forward, y left, z up. Enter tabletop z and footprint **near far right left** (x_min x_max y_min y_max), all in metres. Do not estimate these coordinates from an uncalibrated image. The entire footprint below table height plus 35 mm is conservatively occupied.

Confirm the existing workspace-supervision checkbox. **Initialize policy + grippers** is an explicit physical action. Cold grippers may open/calibrate; do not hold an object during initialization. The first trial rejects meaningful right-arm/gripper changes and keeps wheels and lift parked. Disconnect and reconnect before returning to manual planning or navigation.

Inspect every simulator segment and the live views. Scene clearance must be confirmed again for every segment. Observations expire after 30 seconds, including inference, planning and review. Initial SDK collision compilation may make the first observation expire; recapture when prompted.

The simulator shows URDF joint/link/tool-tip motion, native jaw values and measured table geometry. It is a **kinematic preview**: cup contact, friction, object collisions and grasp success are not simulated. No physical cup-task success has been established. Incompatible or unsafe predictions are rejected, without substituting a hand-coded pick-and-place.

## Local model server

Press **Start fine-tuned model**, or run:

    pwsh -File scripts/Start-PolicyServer.ps1

Default merged local-v1 / iter_000001000 export:

    D:\s\models\axol-experiments-20261029\cosmos-axol-pretraining\vllm-policy\model

The later refine-v3 checkpoint has not been exported or selected. Weights remain outside Git.

The launcher uses the cached GPU image axol-cosmos-vllm-omni:0.30.0 and container axol-policy-preview. On another installation, build that image from policy/Dockerfile and pass -ModelRoot. Incompatible existing containers are refused. Model and policy mounts are read-only; no robot credentials or transport are provided.

Host endpoints bind to loopback: 8011 for the gateway, 8009 for vLLM. Check http://127.0.0.1:8011/health. Starting the model never initializes hardware.

Four native 960x600 PNG views form a 1920x1200 mosaic: head stereo on top, wrists below. Preprocessing matches Cosmos-Framework 7738e9e7969e30160163b9d7941782fefd6eaa5c: bicubic antialiased tensor resize to 307x192, reflection padding at the right to 320x192, and the verified training JSON prompt format. Training dataset dependencies are not imported by the gateway.

Native channels are left seven absolute joints, left gripper, right seven absolute joints, right gripper. Joints use radians; grippers use 0 closed / 1 open. The adapter conditions on measured state and removes that conditioning row from the returned future actions.

The local preview service uses port 8012 and a fresh per-app token. It has no robot command endpoint. Closing the app ends the preview process. Focus loss during motion stops the cycle; opening the simulator while stationary retains the preview.

## Validation

Run the checks in AGENTS.md. Policy tests cover full-horizon bounds, prefix coherence/timing, table clearance, gripper mapping, camera ownership, stale observations, preview identity, replay invalidation, explicit Start and repeated observation without automatic execution.

A gateway smoke test using an upscaled archived reference mosaic returned finite 32x16 output in approximately 4.5 seconds on the local RTX 5090 Laptop GPU. This validates the serving contract, not live-camera task performance. Gateway preprocessing also matched the pinned training resize/padding pixel for pixel.
