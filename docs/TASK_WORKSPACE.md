# Task workspace reference

The current interface and execution workflow are documented in
[Arms / Wheels controls](OPERATOR_CONTROLS.md). The sections below describe
retained camera/action presentation and legacy reviewed-protocol behavior;
legacy checkbox/playback flows are not exposed by the current operator UI.

# Axol task workspace

The desktop opens on **Tasks**: instructions and ordered task cards on the left, live head/wrist views and an embedded motion preview on the right. **Manual controls** contains driving, navigation and individual arm controls. **Setup** contains connection settings, measured table geometry, saved poses and local model configuration. At compact window sizes, switch between cameras and preview. The bottom stop controls remain outside scrolling content.

Camera images scale with the available width and height while preserving the full field of view. The head/wrist mosaic switches between stacked, side-by-side and single-row arrangements as its display area changes shape. With no motion preview, cameras use the full observation area; an empty preview does not reserve space. The task column stays bounded so larger windows give the extra room to live images. Resizing changes layout while retaining the existing image controls and video buffers.

The embedded motion preview retains the viewing angle chosen with Shift + mouse wheel when playback or a new inference starts. Framing fits the complete planned path; live arm feedback and its expiry do not recenter or rescale the view. This also applies to visualization-only previews. Ordinary scrolling does not rotate the view. Right-click for explicit Front view or Rear view. Shoulder labels L/R and the Front arrow stay anchored to the robot; teal always identifies its left arm and gold its right, even when the hands cross.

## Start in simulation

Build with `dotnet build Axol.slnx -c Release`, then launch:

```powershell
.\scripts\Start-Controller.ps1 -Simulation
```

Connect explicitly. Simulation uses the existing local adapter, arm and camera processes; connection alone enables no motors. Use Arms / Wheels controls; select the optional table model under Setup → Advanced. Initial gripper preparation may calibrate/open them.

Start the fine-tuned motion service with **Start fine-tuned model**, or `scripts/Start-PolicyServer.ps1`. Its health/model contract must identify `local-v1/iter_000001000`. Configure a separately running local Cosmos vision service with an OpenAI-compatible `/chat/completions` endpoint and structured JSON output. The initial completion settings come from the existing Cosmos configuration; subsequent task settings are independent. **Check local models** checks both services, including an uncertain-evidence vision probe. Both must pass before starting tasks. There is no cloud completion fallback. The simulator's green camera images cannot establish a real object-task success.

## Current operator flow

The operator interface is now **Arms / Wheels / Setup**. See
[Arms / Wheels controls](OPERATOR_CONTROLS.md) for the current workflow and
protocol/authority behavior. **One chunk / Continuous** replaces mandatory
per-inference review. Preview is optional; Start validates fresh data and executes.

## Persistent stop controls

**Freeze / Hold**, Escape (including text entry), and the tray's **Freeze / Hold** action cancel the run, outstanding predictions, pending replacement and return planning. The robot requests stationary wheels and holds measured arms/grippers with torque retained. Confirmation requires newer arm feedback and a stationary base; unavailable communication shows **Hold unconfirmed**. Repeated Freeze remains effective. No automatic restart follows. These software controls do not replace the physical emergency-stop circuit.

**Return to start & stop** uses only the explicitly selected saved pose in Setup. Capture/name a measured pose or select an existing one; selection never defaults automatically. Robot/model identity and Real/Simulation mode must match. Return stays disabled without a compatible selection, fresh enabled arms, a supported adapter or usable table geometry.

Pressing Return authorizes that operation: cancel the task, freeze, confirm holding, plan from fresh measured joints, independently validate, then execute. It moves both arms, preserves current gripper positions, and keeps the base/lift stationary. It never initializes motors, clears faults, releases an object, substitutes another pose, or reverses an old task trajectory. Joint, speed, acceleration, tracking, self/cross-arm collision and measured table checks apply. Failure holds and explains why; arrival displays **At start · stopped**. Freeze interrupts any stage.

## Task parameters

The Tasks editor shows the instruction, optional **Done when** condition, time limit (1–600 seconds), and execution mode above **Preview** and **Start**. In Continuous mode, **Continuous completion** selects manual stop/time limit or automatic goal detection. Preview and execution send the instruction and any distinct completion condition together to the motion model. Leaving the condition blank uses the instruction as the goal. Each saved card shows the effective goal and time limit; choose **Edit** to change them.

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
tracking, stationary-base, contact-torque, and configured remote authority checks
remain. The recorded pose, preparation carry/unfold, parked-frame/table handoff,
and return-to-start remain unchanged. Already confirmed table geometry, when
available, is retained as a binding for that unchanged preparation handoff; it
is not represented as a checked table in a model-led task preview.

### Task failure delivery

A robot-local stop emits a run-bound failure notification immediately. An
in-flight task heartbeat received after that stop preserves the original reason
and epoch; it cannot replace the cause with repeated “Expired task authority”
errors or stop/renew a newer run. A one-chunk completion arriving during the
heartbeat tick is preserved as well, rather than being replaced by an expiry. The app stops its pending inference and reports
the failure instead of waiting for the overall task time limit. This does not
extend the selected remote movement authority budget or the robot-local safety deadlines.

Task cards use their task identity as a stable rendering key. Named editor,
button and expandable controls also retain stable keys as optional descriptions
appear or disappear. Editing/removing a task or changing the draft execution
mode must not reuse another task's styled controls, callbacks or displayed mode.
The headless UI regression edits one of two tasks, repeatedly changes draft mode,
and checks that the remaining card and its Edit action still target the same ID.
