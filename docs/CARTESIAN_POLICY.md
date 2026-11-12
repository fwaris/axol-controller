# Cartesian policy experiment

This experiment learns demonstrated hand motion from FK-derived action labels.
Dataset conversion does not run IK, search elbow configurations, or change source
records. Runtime posture selection is a separate controller responsibility.

## Supervised One chunk and Continuous trials

The app supports Cartesian **One chunk** and **Continuous** with the matching
adapter and model contract `execution: continuous_v1`. Select the desired mode
on the task, inspect Preview, and use Start while supervising. The first task action may be
labelled **Initialize grippers & Start** because calibration can open cold jaws.
Each Start captures a fresh observation, predicts one chunk, resolves IK using
Table ready as the initial posture preference, validates the resulting joint path,
executes its accepted full route or bounded prefix, and then holds. Preview does
not authorize motion. A legacy `single_chunk_v1` server still permits only One chunk.

Continuous reuses the existing single-inference/latest-unplanned-slot pipeline
and independently validated joint-trajectory handoffs. Each result retains its
own fixed measured-tool observation anchor. IK starts near measured joints when
holding, or the committed future handoff posture while moving; the Table ready
reference remains available for One chunk and read-only Preview. Changing an IK
seed never changes the prediction's coordinate frame.

The task and adapter additionally negotiate `cartesian_continuity_version: 1`
alongside `cartesian_execution_version: 1` and `continuity_version: 1`. The adapter
rejects missing/mismatched support. Parent identity, epoch, observation lifetime,
joint position/velocity/acceleration continuity, jaw ordering, full path validation
and stopping reserve remain enforced. A late successor leaves the current route
intact; its validated stop reaches hold. No reply can restore revoked authority.

Cartesian waypoints skip the additional bounded joint-space smoothing pass,
which could break the tighter 1 mm horizontal and 5° tool-orientation audit.
Quintic retiming and C2 joining still apply. Final clearance adjustments are audited
against the original tool targets; partial approaches use committed pose/jaws when
there is a parent, while keeping the original observation anchor for raw targets.
The configured remote authority timeout and robot-local safety checks are unchanged.

Start the new model service with `scripts/Start-CartesianServer.ps1` (Continuous
by default; `-Execution OneChunk` restricts it to single moves). Stop the existing
port-8010 model container first. The previous single-chunk container and joint
model remain available for rollback; run only one GPU model at a time. This uses
the same checkpoint and normalization. It does not retrain or improve prediction
accuracy. Native denoiser RTC prefix delivery remains separate from this validated
trajectory-stitching integration.

The eight retained cup-task joint predictions are also replayed as FK-derived
Cartesian targets through the real F# planner and independent Python validator.
All eight produce validated prefixes, including moving C2 boundaries and final
stops above the enabled clearance floor. This is a controller regression using
recorded numeric targets, not a comparison of Cartesian model prediction quality
or evidence of successful grasping. The simulator uses ordinary JSON numbers at
its protocol boundary; strict finite-value validation remains unchanged.

Tasks now explicitly negotiate fresh-observation retry support. Frames exposed
during initialization, or lacking a valid measured-pose match, are reacquired
without granting new authority or extrapolating joints. See the observation
timing and unchanged bounds in [continuous inference](CONTINUOUS_INFERENCE.md).

Preview, One chunk and Continuous share a ten-second search allowance across
Cartesian resolution and clearance IK. They retain a contiguous solved prefix so
retiming, independent validation and delivery can finish within the observation's
original lifetime. The raw 32 targets remain
available for inspection. This bounds numerical search, not motion safety. If a later target is unreachable or exhausts
that budget, it retains only the contiguous, fully solved bimanual prefix; the
remaining rows hold its last target and jaw commands. Both implementations audit
that padding, and the ordinary planner still validates the complete trajectory
and stopping reserve. Failure on the first target or cancellation yields no route.
Preview reuses the same IK solution for validation instead of solving twice.
The latest eight numeric Cartesian inputs are recorded under desktop diagnostics
for exact replay, with measured state, fixed anchor and raw predictions; no images,
task text or movement authority are recorded.

The server, adapter and task intent negotiate this path explicitly. Old
`preview_only` servers remain preview-only. Both F# and Python audit final repaired
waypoints against the original anchored tool targets: 1 mm horizontal tolerance,
at most 200 mm upward correction, at most 5 degrees rotation, and unchanged jaw
ordering. A partial approach may stop toward the first raw tool target, holding
the measured jaws; the same correction bounds apply to that interpolated target,
including the cumulative lift from both IK and retargeting. Existing native
trajectory validation, SDK collisions, scene-height guards, observation lifetime,
tracking, local watchdogs and the configured remote-authority budget still apply.
Canceled or stale responses cannot start motion. No Cartesian RTC handoff is
enabled yet, and this checkpoint has not been promoted over the joint policy.

Build/start the local model with `scripts/Start-CartesianServer.ps1 -Build` after
stopping other GPU model containers. It uses port 8010 and the existing export on
D:, and preserves other containers. The image is
`axol-policy-vllm:0.30.0-cartesian-execution.1`; the container is
`axol-cartesian-single-chunk`. Stop it to restore the original joint-policy
container on port 8009, or the retained preview-only Cartesian container on 8010.
Model-server startup itself has no robot connection or movement authority.

## Local storage

Use `D:\s\datasets\axol_pre_training-1c4ee360` for the pinned public source,
`D:\s\datasets\axol-cartesian-v1` for converted labels, and
`D:\s\models\axol-cartesian-experiment` for dependencies, logs and checkpoints.
None belongs in Git or OneDrive. Under WSL these paths begin with `/mnt/d/`.

The old source directory contained OneDrive placeholders. Recalling those files
through `robocopy` was stopped. Already resident files were copied with `/XA:O`;
`training.fetch_dataset` verifies their Git/LFS hashes and downloads missing or
invalid files directly from Hugging Face, with eight workers by default. It pins
dataset revision `1c4ee3601114cf8e7ffd3ecf1e35ebb56f02ca56`. Numeric records are
processed before video. `--episode 0` can prioritize all four pilot videos.
The original OneDrive directory is preserved but no training path references it.

## Live progress monitor

Run `dotnet fsi training/Monitor.fsx` from this checkout, then open
`http://127.0.0.1:8765/`. The local HTML page refreshes every five seconds and
shows verified downloads, converted labels, both 1,000-update runs, training and
held-out losses, checkpoint metadata, GPU use and recent logs. It only reads
experiment files and GPU statistics; it has no training or robot controls.

The monitor binds to loopback only. `--root`, `--data`, `--download-report` and
`--port` can select another local experiment. `--check` runs parser/status checks
without starting a server, and `--snapshot` emits one JSON sample. Stop the
monitor process to close it; closing the browser does not stop training.

The remaining-time estimate covers training updates only, excluding validation
and checkpoint saving. A quiet log is reported as unconfirmed activity, not as
completion. Validation points show how many of the fixed 16 windows have been
recorded; the displayed mean is provisional until all 16 arrive. Training loss
is not a physical manipulation score.

## Label and conditioning contract

`training/geometry/axol-recording-v1.urdf` is the archived SDK model, identified
by SHA-256 in its provenance file. The dataset provides no per-episode physical
calibration or lift measurement. Matching the independent SDK FK implementation
verifies our calculation; it does not establish the physical calibration of every
recording. This limitation must remain visible in evaluation.

`training.convert_dataset` checks channel order, radians, contiguous frame indices
and the 60 Hz timestamp grid. It computes desired tool poses from **action target
joints**, and observed poses separately from **measured observation joints**.
Each 32-step chunk samples every fourth record (15 Hz), starting at offset zero,
matching the existing action sampler. All targets use the same observed anchor:
`inverse(T_observed) * T_target`. Jaw commands are copied without conversion or
clamping, including small measurement excursions in the source.

Each hand has XYZ translation, two rotation-matrix **columns** (6D), then jaw:
left ten values followed by right ten. State conditioning is the two measured
absolute root-frame tool poses plus jaws. Action conditioning is relative to
each hand's fixed measured anchor. Contract JSON binds geometry, units, ordering,
preprocessing, timing and train-only normalization with a canonical SHA-256.

Complete scenes, including terminal A/B variants, stay together in seeded
80/10/10 scene-group splits. The current dataset yields 801/100/99 episodes and
1,000,626 frames. Normalization uses only the 175,044 training windows.

Images use the current desktop pipeline: native four-view mosaic, bicubic resize
to 307×192, then reflection padding to 320×192. The previous training loader used
an intermediate bilinear camera resize. Both Cartesian and matched joint-control
experiments use the new identical preprocessing and split; do not attribute a
comparison against the old model solely to action representation.

## Training

`training.stage_dependencies` downloads pinned public dependencies directly to
the experiment root. The training framework is revision
`0771793ad9d547c7fc3c6ff378a8d2e9b95e5d83`. The existing vLLM runtime has its own
separately pinned framework revision. Keep both recorded in artifacts.

Run the modules with the existing CUDA Python environment under WSL. For example:

```sh
python -m training.run --root /mnt/d/s/models/axol-cartesian-experiment \
  --data /mnt/d/s/datasets/axol-cartesian-v1 --stage base
python -m training.run --root /mnt/d/s/models/axol-cartesian-experiment \
  --data /mnt/d/s/datasets/axol-cartesian-v1 --stage pilot --name cartesian-pilot
python -m training.run --root /mnt/d/s/models/axol-cartesian-experiment \
  --data /mnt/d/s/datasets/axol-cartesian-v1 --stage train --name cartesian-1000
```

The three-update pilot uses one verified training episode and no validation
prefetch. Full training refuses to start until all camera files are verified.
The 1,000-update recipe uses BF16, rank-8 LoRA and trainable action input/output
heads. It saves every 250 updates and evaluates 16 fixed held-out windows every
100 updates, preserving training RNG state. Metrics and launch arguments are
written under `logs/`. `--representation joint --name joint-control-1000` uses the
same base, scene split, images, sampling and compute budget for a matched control.

The 2026-11-08 `cartesian-pilot-03` run completed all three updates and saved its
checkpoint on the RTX 5090 Laptop. Peak PyTorch allocation was 10,011,490,304
bytes; an update after warmup took 2.22 seconds. These are feasibility results,
not evidence of convergence or manipulation quality. No hardware was enabled.

### Resuming a failed local run

`cartesian-1000` completed 1,000 updates on 2026-11-08. The first joint comparison
attempt stopped around update 867 with a PyAV host-memory allocation error while
decoding episode 455, frame 600. The same video window decodes successfully in
isolation. Process memory had risen from roughly 3.5 GiB to 13 GiB after saving
checkpoints, leaving little room in the 15.5 GiB WSL environment.

The loader now decodes synchronized views incrementally instead of retaining all
132 native RGB images. The original and new loaders produce identical image and
action hashes for both the first training window and the failed window. The
two-window replay reduced peak resident memory from 977,108,992 to 774,238,208
bytes. All decoders close on success and on failures; malformed or incomplete
windows still fail rather than being silently skipped.

The training recipe releases unused host allocator pages before data loading
at checkpoint intervals and records host resident memory, swap and available RAM.
This does not change model values, GPU optimizer state, preprocessing or labels.

Use `dotnet fsi training/RunExperiment.fsx --resume-joint` to preserve a completed
Cartesian run and resume a failed joint comparison. The lower-level command is
`python -m training.run ... --stage train --representation joint
--name joint-control-1000 --resume`. Resume requires a completed checkpoint with
model, optimizer, scheduler and trainer state. It verifies the representation,
dataset and single-sample configuration, restores training state strictly, and
continues the deterministic sample sequence at the checkpoint update.

Previous logs, metrics and configuration are retained under `logs/history/`.
Uncheckpointed updates are removed only from the active loss curve and rerun;
the original diagnostics remain in that history. `--resume --dry-run` checks the
resume bindings without starting training or replacing logs.

The resumed comparison completed update 1,000, its checkpoint save and all 16
final validation windows on 2026-11-08, exiting successfully. Training host RSS
stayed around 3.5 GiB through the resumed updates with zero logged swap. The
original inference service was restored. Fifteen training regressions passed,
including deterministic sampler continuation, decoder cleanup and resume-history
preservation. The live monitor now exposes sampled host RAM as well as GPU use.
Both checkpoints completed policy-output evaluation below. Completion of training
is not approval for physical execution.

## Serving and controller staging

`training.export` merges LoRA one layer at a time on CPU into a new artifact.
It never replaces the running service. The Cartesian serving extension uses
`AXOL_ACTION_CONTRACT` to load its model-side contract, requires an exact contract
ID and observation anchor ID, normalizes measured state and denormalizes output.
Omitting this configuration retains the original 16-channel joint contract.
Cartesian RTC uses version 2 and 20 normalized channels; version 1 remains the
native-joint format. Both leave measured state, video and padded channels alone.

`Axol.Motion/CartesianActions.fs` provides typed tool actions, fixed-anchor frame
conversion and FK conversion of committed trajectory samples for RTC. This is a
pure representation layer with no movement authority. The Cartesian contract is
not selectable for robot task execution. The experimental model is accepted only
by the read-only Preview transport; production task readiness still requires the
existing joint-policy model. This prevents a normalized experimental joint model
or a Cartesian model from being treated as the original raw-joint policy.

### Matched 1,000-update checkpoint comparison

The definitive comparison is under
`D:\s\models\axol-cartesian-experiment\evaluation\heldout-1000-v2`.
It uses 16 deterministic test-episode windows, identical camera pixels, instructions,
seed 42, 16 diffusion steps, guidance 1.5 and flow shift 5. Both checkpoints were
trained from the same base and scene split for 1,000 updates. Errors are measured
against demonstrated action-target FK in robot-root coordinates, across 32 steps
and both hands, before runtime corrections. Jaw decisions use a 0.5 threshold.

| Metric | Cartesian output | Matched joint output |
|---|---:|---:|
| Mean tool-position error | 127.0 mm | 120.6 mm |
| Mean tool-orientation error | 19.44° | 20.50° |
| Mean absolute jaw error | 0.322 | 0.196 |
| Jaw open/closed agreement | 72.75% | 88.28% |
| Median local inference round trip | 1.350 s | 1.394 s |

These small-sample, open-loop results do not establish a Cartesian advantage or
successful manipulation. The Cartesian model improves mean orientation slightly
but is worse on position and jaws. Keep the existing policy for execution.
An earlier `heldout-1000` attempt used centred padding and is superseded: training
and desktop preprocessing reflect-pad all 13 pixels on the **right**. A regression
now verifies that convention. Do not combine the two attempts.

`dotnet fsi training/CompareModels.fsx` starts each exported checkpoint in turn on
the local GPU, evaluates fixed inputs on loopback port 8010, then restores the
original inference container. Exports are separate from the original model.
The exporter preserves the Edge backbone, temporal compression and rotary
embedding metadata omitted by the pinned converter; model weights are unchanged.
The vLLM extension serves `/v1/axol/contract` in-process, without a Python gateway.

The source data under `D:\s\datasets` contains no cup-labelled episode. The eight
retained cup-task predictions have measured joints and joint actions but no
synchronized camera inputs. They cannot support a matched model comparison. Their
FK → Cartesian IK replay validates controller behavior only. All eight resolve
and yield a validated trajectory/prefix with the archived SDK 0.2.37 geometry
(median 88 ms on this workstation, no calibrated scene table). Of the 16 generated
Cartesian test chunks, 13 resolve and pass the independent Python FK/bounds audit;
only two yield a validated trajectory/prefix. Others fail self-collision checks,
IK feasibility, or the eight-second search budget. No failed route is executed.

### Read-only runtime integration

Preview discovers a versioned model contract and sends measured tool state. The
returned 32×20 raw values retain their fixed observation anchor and remain visible
in the Actions table. Position columns are metres, rotation columns are 6D matrix
columns, and jaw values retain the existing convention. The Input row is in root
coordinates; prediction rows are relative to their respective observed hand.

`CartesianPlanner.fs` uses the existing Table ready joint posture as the preferred
seed for the first Cartesian IK solve, then warm-starts successive rows from the
previous solution. Measured joints remain the observation anchor and the actual
trajectory start; seeding never commands a move to Table ready. The measured
posture, reference posture and bounded nearby seeds remain available when a solve
fails. `CartesianIkReference` separates this preference from action frames so a
different reference can be evaluated later without relabelling the model. Missing
Table ready calibration is reported explicitly. The planner allows up to 5° orientation
adjustment when exact IK fails. It retains the current 200 mm maximum upward
correction. The resulting joint route passes the existing full trajectory checker,
including enabled surface clearance and the selected measured-table model. Measured
tables must still be bound to the parked base frame. Changing geometry settings,
epochs, tasks or observations invalidates pending previews. A validation rejection
leaves inspectable targets and an explicit failure; it grants no authority.

The robot independently audits the anchor, geometry identity, native joint limits,
horizontal/orientation/lift bounds and jaw order. Display geometry must match the
resolved joints and contain no executable plan. Connect remains read-only; neither
Preview nor playback enables motors, initializes grippers or installs a trajectory.
Execution watchdogs, tracking checks and the configured remote budget are unchanged.

Recording geometry `9451ddfb…` and SDK 0.2.37 geometry `9372aebf…` have different
URDF hashes but identical complete joint definitions, including origins, axes,
limits and fixed tool frames. The app ships both archived URDFs and checks their
pinned hashes and joint-tree equality before allowing this compatibility. Predictions
retain the training geometry identity, while preview bindings and collision checks
use the current runtime identity. Unknown geometry is rejected.

The real read-only cup-task Preview completed through the experimental vLLM
container, F# IK/trajectory validation and robot audit with the scene minimum kept
at 0.580 m. The UI reported successful validation, displayed raw targets and the
corrected route, and stated that execution was disabled. Telemetry remained
`ReadOnlyArms` with no plan; the base stayed disabled and disarmed. Cameras were
live, but the captured scene was very dark/noisy, so this is an integration check,
not evidence that the model identified the cups or planned a correct grasp.

Remaining work before Cartesian execution: improve held-out prediction quality,
extend collision-aware posture selection, audit the final adjusted trajectory against
raw Cartesian constraints, and connect committed-trajectory Cartesian RTC prefixes
to the acknowledged continuous handoff state machine. Do not promote this checkpoint
or relax guards to compensate for prediction errors. Physical trials remain
supervised; retain the original joint image and configuration for rollback.

Verification for this integration: the full F# solution passed 502 tests; the
robot suite ran 453 tests successfully with two skips. Policy/training suites
passed 25 tests. Focused adapter/preview tests passed after the final binding
changes, and all three fixed-layout UI tests passed after the 20-column heading
fix. Fantomas and the benchmark consumer build passed. The original joint-policy
container and port 8009 configuration were restored after the live Preview.
The final desktop build was reopened disconnected: Windows automation failed
during the final reconnect with `foreground window did not report a process id`.
No physical movement was requested during this verification.

On 2026-11-09 the usual Debug controller build was updated with the Table ready
IK reference and tested against fresh, well-lit cup-task camera inputs. The live
32-step Cartesian Preview passed full joint-route validation with the existing
0.580 m scene minimum. Local playback reached its final frame; robot telemetry
remained `ReadOnlyArms`, without a plan, with the base disabled and disarmed.
The initial cold inference took 6.88 seconds at the model server; this is not a
steady-state latency measurement. All 504 F# tests passed; the Python adapter
suite ran 455 tests successfully with two skips. Fantomas and the benchmark
consumer build passed. The app is left connected read-only to Cartesian Preview
at `http://127.0.0.1:8010`, served by `axol-eval-cartesian-1000-46fa7b`.
The original joint-policy container is stopped to free the single GPU and remains
available for rollback. Cartesian task execution is still disabled; use the task's
Preview button and Play / replay for this experiment. Red low-height outlines
refer to the uncorrected target; a successful validation message refers to the
separately corrected joint route. This test does not demonstrate grasp success.

Model readiness distinguishes an executable joint policy from a healthy
preview-only model. A Cartesian server displays “Cartesian model · Preview only”
and disables task Start while keeping Preview and Set pose available. Start checks
model compatibility before parking/preparing arms or initializing grippers; the
probe carries its own request identity. Focus loss, Freeze, session changes and
changed task/model settings invalidate pending starts. The old “Expected fine-tuned
vLLM model axol-local-v1…” message is reserved for an incompatible ordinary server,
not a recognized experimental Cartesian model.
The readiness fix passed all 506 F# tests, including headless checks for disabled
Start and enabled Preview/Set pose, plus cancellation and stale-probe regressions.
Formatting and the benchmark build passed. Live Windows verification showed the
preview-only notice and disabled Start immediately after reconnect; telemetry
remained read-only, with the base disabled and disarmed. The robot adapter was
unchanged from the preceding successful 455-test Python run (two skips).
