# Axol task workspace

The desktop opens on **Tasks**: instructions and ordered task cards on the left, live head/wrist views and an embedded motion preview on the right. **Manual controls** contains driving, navigation and individual arm controls. **Setup** contains connection settings, measured table geometry, saved poses and local model configuration. At compact window sizes, switch between cameras and preview. The bottom stop controls remain outside scrolling content.

Camera images scale with the available width and height while preserving the full field of view. The head/wrist mosaic switches between stacked, side-by-side and single-row arrangements as its display area changes shape. With no motion preview, cameras use the full observation area; an empty preview does not reserve space. The task column stays bounded so larger windows give the extra room to live images. Resizing changes layout while retaining the existing image controls and video buffers.

The embedded motion preview retains the viewing angle chosen with Shift + mouse wheel when playback or a new inference starts. Framing fits the complete planned path; live arm feedback and its expiry do not recenter or rescale the view. This also applies to visualization-only previews. Ordinary scrolling does not rotate the view. Right-click for explicit Front view or Rear view. Shoulder labels L/R and the Front arrow stay anchored to the robot; teal always identifies its left arm and gold its right, even when the hands cross.

## Start in simulation

Build with `dotnet build Axol.slnx -c Release`, then launch:

```powershell
.\scripts\Start-Controller.ps1 -Simulation
```

Connect explicitly. Simulation uses the existing local adapter, arm and camera processes; connection alone enables no motors. In Tasks or Setup, choose Model-led (clear the measured-table checkbox) or measured-table checking. Confirm supervision and explicitly prepare the policy/grippers in Setup. Measured-table mode additionally requires actual table coordinates. Initial gripper preparation may calibrate/open them.

Start the fine-tuned motion service with **Start fine-tuned model**, or `scripts/Start-PolicyServer.ps1`. Its health/model contract must identify `local-v1/iter_000001000`. Configure a separately running local Cosmos vision service with an OpenAI-compatible `/chat/completions` endpoint and structured JSON output. The initial completion settings come from the existing Cosmos configuration; subsequent task settings are independent. **Check local models** checks both services, including an uncertain-evidence vision probe. Both must pass before starting tasks. There is no cloud completion fallback. The simulator's green camera images cannot establish a real object-task success.

## Instructions, review and continuous execution

**Visualize only** on a task card captures the current cameras and read-only arm pose, asks the fine-tuned motion model for one prediction, and displays illustrative geometry. It requires a connected robot with a parked, disarmed base and fresh cameras/arm feedback. It does not require table measurements, **Prepare robot**, a completion model, or motor enabling. Start the fine-tuned motion model in Setup if it is not running.

This display is labeled **Visualization only**. It has no executable plan or playback receipt; **Execute this motion** stays disabled. Table clearance, collisions, actuator limits and motion timing are unvalidated, and the four-second playback is illustrative. Where read-only gripper telemetry is unavailable, the display explicitly notes the assumed open grippers. Transferred display snapshots retain exact camera/pose bindings within a separate five-second transfer window; execution retains its existing freshness limits. Configure the measured workspace and generate a new validated preview through **Preview inference** before executing anything. Visualization is discarded by Freeze or disconnect; it cannot be promoted into execution.

Sending text adds a pending card; it never starts motion. Set **Done when** and the run limit (default 120 seconds, range 1–600). The instruction is passed directly to the fine-tuned policy without automatic task decomposition. Move cards up to arrange a flow; **Start queued flow** authorizes the displayed pending sequence. Messages sent afterward remain pending for a later flow.

**Review each inference** is the default. The app captures synchronized views, binds them to robot-time measured pose history, infers, independently validates, and displays the trajectory. Play the complete current preview, then press **Execute this motion**. The robot verifies the exact plan ID and digest and consumes its playback receipt. Scrubbing or changing playback speed requires complete playback again. Motion completion prepares a new preview.

**Continuous** explicitly authorizes repeated inference and motion. **Start task** begins directly; **Preview first motion** adds a one-time playback/execution review before continuous execution. Playback itself grants no motion authority. Task cards carry current state and significant evidence rather than one message per inference.

Inference and app-side F# trajectory planning run alongside robot-local execution at 120 Hz. The retained `Axol.Motion` service computes curves and geometry from the robot's authenticated model; the robot independently validates them before execution. Only one validated replacement can wait for handoff. Quintic transitions preserve position, velocity and acceleration; elapsed prediction prefixes are discarded. Motion is retimed conservatively, with lookahead covering two measured inference/planning latencies plus stopping/transport margins. If a valid replacement cannot arrive in time, the validated path ends at rest. Invalid replacements use a bounded stopping path. Interrupted runs require Resume or a new Start, as appropriate.

Task motion uses the separate authenticated arm heartbeat channel with a 500 ms input-to-robot authority budget. Heartbeat sending and reading run independently of serialized command acknowledgements. Local servo/feedback/tracking and SDK watchdogs are unchanged; delayed or expired packets cannot resume motion. See [the arm authority protocol](ARM_CONTROLLER.md#independent-remote-arm-authority).

Typing a subsequent prompt does not interrupt an authorized task. Manual keyboard driving still requires focus. Continuous tasks and explicit returns can continue unfocused/minimized while application heartbeats remain fresh. App exit, lost connections, stale cameras/telemetry, faults and Freeze revoke authority.

**Pause** retains the task and its authorized remaining flow, cancels predictions, and requests a controlled hold. **Resume** starts a new run from fresh views. Editing a paused card discards the previous run and returns the edited instruction to the composer.

## Persistent stop controls

**Freeze / Hold**, Escape (including text entry), and the tray's **Freeze / Hold** action cancel the run, outstanding predictions, pending replacement and return planning. The robot requests stationary wheels and holds measured arms/grippers with torque retained. Confirmation requires newer arm feedback and a stationary base; unavailable communication shows **Hold unconfirmed**. Repeated Freeze remains effective. No automatic restart follows. These software controls do not replace the physical emergency-stop circuit.

**Return to start & stop** uses only the explicitly selected saved pose in Setup. Capture/name a measured pose or select an existing one; selection never defaults automatically. Robot/model identity and Real/Simulation mode must match. Return stays disabled without a compatible selection, fresh enabled arms, a supported adapter or usable table geometry.

Pressing Return authorizes that operation: cancel the task, freeze, confirm holding, plan from fresh measured joints, independently validate, then execute. It moves both arms, preserves current gripper positions, and keeps the base/lift stationary. It never initializes motors, clears faults, releases an object, substitutes another pose, or reverses an old task trajectory. Joint, speed, acceleration, tracking, self/cross-arm collision and measured table checks apply. Failure holds and explains why; arrival displays **At start · stopped**. Freeze interrupts any stage.

## Local completion

The local vision evaluator checks fresh head and wrist views against **Done when** asynchronously, with one current request and no backlog. It returns structured visual evidence: in progress, completion candidate, uncertain or failed. A candidate requests a controlled hold and a second check from newly captured stationary views. Only stationary confirmation completes the card and advances the already authorized flow.

Uncertainty, occlusion, evaluator errors and expired limits produce **Needs attention**. No outcome is assumed successful. The workspace shows measured inference and completion-check times; slow or competing GPU work can cause conservative retiming or a hold. Live GPU performance and physical task success require commissioning on the actual system.

## Action inspection

The observation panel has independent **Visualization** and **Raw actions** switches.
Both choices are remembered across restarts; the first launch shows visualization
and hides raw actions. With both off, cameras use the available area. Compact windows
retain the Cameras / Actions selector. Enabled sections share the panel side by side
at widths of at least 800 pixels and stack below that width.

Raw actions are a read-only numeric table: input state, then native steps 0–31,
with seven joint targets and one gripper channel per arm, left before right.
Joint values remain radians; grippers use 0 closed / 1 open. Values are neither
clamped nor converted into the validated execution trajectory. Assumed input gripper
positions are identified. Scroll horizontally for all channels and vertically for
all steps. Only the latest accepted prediction is retained in memory; geometry
failure does not discard its values.

Hiding visualization pauses its local playback without changing the robot command.
Showing it again preserves the viewing angle and position and requires an explicit
replay. Hidden playback cannot complete a required preview review. Native camera,
canvas and inspection controls retain their parent chain across ordinary UI updates.

## Persistence and compatibility

Task history/settings live in `%LOCALAPPDATA%\Axol.Controller\tasks.json`, separately from credentials and saved arm poses. No frames or live authority are persisted. Active/paused cards reopen as interrupted; model readiness and run/session identities are never restored. The start-pose selection is optional.

Legacy reviewed/manual arm commands and protocols remain supported. The new task adapter negotiates capabilities and binds commands to connection generation, motion epoch, run ID, observation ID and exact trajectory digest. Fine-tuned policy execution remains left-arm-only; explicitly authorized saved-pose return is a separate both-arm operation.

## Validation

Development uses simulated transports. Tests exercise exact reviewed execution, continuous handoffs, single pending replacement, dynamic limits/braking, stale authority, cancellation during planning, repeated Freeze, return tracking/collision failures, preserved grippers, pause/resume, authorized flow advancement, false completion and evaluator failure. Headless render checks cover disconnected, preview, running, frozen, returning and fault states at full and compact sizes; camera/reconnect/manual regressions exercise the real desktop boundary.

Run:

```powershell
dotnet test Axol.slnx -c Release
.\.venv\Scripts\python.exe -m unittest discover -s robot\tests -v
dotnet build benchmarks/Axol.Ik.Benchmarks/Axol.Ik.Benchmarks.fsproj -c Release
dotnet fantomas src tests --check
```

Kinematic playback does not simulate contact or prove grasp success. Physical enabling, motion, collision margins, completion quality and GPU contention must be validated separately before relying on continuous operation.

Manual wheel control shows the acknowledged armed/disarmed state and any wheel or arm-control lockout reason. Release all drive keys before arming and keep the controller focused. Wheel inputs are sent every 20 ms independently of acknowledgement latency, with one socket writer, one ordered reply reader and at most 32 outstanding inputs. Arm and navigation transactions remain serialized, and Stop takes priority. Samples carry a conservative robot-clock deadline derived from fresh UI input; the robot rejects expired queued samples and stops at the earlier of that deadline or its 500 ms manual-wheel receipt watchdog (navigation retains 150 ms). The clock estimate uses recent replies with a 5 ms reserve and never advances from wall-clock time. Missing timing support fails closed until the adapter is updated by reconnecting. Expiry and Stop still require a new explicit Arm click; delayed replies cannot restore local authority.

Remote live previews are capped at 320 pixels wide and JPEG quality 40, at up to 5 fps per camera, to reduce interference with timed controls on relayed connections. Native 960x600 policy/task PNG observations retain their independent capture path. A delayed network can still exceed the 500 ms manual-wheel limit; the desktop keeps a bounded timing trace in the local Axol.Controller wheel-fault.log when a wheel command is rejected.

## Optional table geometry at task Start

With **Check measured table geometry for tasks** enabled, Setup → Workspace and preparation requires two separate inputs. **Tabletop height**
starts at 30 inches / 0.762 m; that estimate is accepted as the height. **Table footprint**
is the table's near, far, right and left edges in Axol's robot-root metres. Height defines
the surface level; the footprint locates the occupied table volume for collision checks.
A missing footprint does not require re-entering a valid height. In measured-table mode, Task Start opens Setup
and reports the missing/invalid field. Enter actual edge positions rather than copying
example values; position changes invalidate the old footprint and confirmation.


### Model-led task environment

Tasks and Setup expose **Check measured table geometry for tasks**. Turning it
off selects **Model-led**: learned-policy tasks use the existing camera/state
inputs and do not require manual table height or footprint entry. This mode does
not independently validate table contact or other unmodeled scene obstacles;
the operator confirms supervision before preparing or starting. The existing
reviewed/continuous choice, explicit Start, and Freeze / Hold behavior remain.
Changing the environment choice clears that confirmation and any old task
preview, sends no motion command, and is locked during a run.

The app negotiates `model_led_workspace` support before enabling this path.
`task_begin` binds `table_mode` (`measured` or `model_led`), explicit `supervised`
confirmation, and optional known geometry to the run and request digest. F# and
robot-side acceptance independently check these bindings. Missing mode retains
strict measured-table behavior; incompatible adapters cannot authorize model-led
mode. Preferences use optional `task_table_mode` workspace storage; older files
retain measured-table mode, and no confirmation or authority is restored.

All existing SDK/self-collision, joint, gripper, trajectory, camera/feedback,
tracking, stationary-base, contact-torque, and 500 ms remote authority checks
remain. The recorded pose, preparation carry/unfold, parked-frame/table handoff,
and return-to-start remain unchanged. Already confirmed table geometry, when
available, is retained as a binding for that unchanged preparation handoff; it
is not represented as a checked table in a model-led task preview.
