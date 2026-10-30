# Axol task workspace

The desktop opens on **Tasks**: instructions and ordered task cards on the left, live head/wrist views and an embedded motion preview on the right. **Manual controls** contains driving, navigation and individual arm controls. **Setup** contains connection settings, measured table geometry, saved poses and local model configuration. At compact window sizes, switch between cameras and preview. The bottom stop controls remain outside scrolling content.

Camera images scale with the available width and height while preserving the full field of view. The head/wrist mosaic switches between stacked, side-by-side and single-row arrangements as its display area changes shape. With no motion preview, cameras use the full observation area; an empty preview does not reserve space. The task column stays bounded so larger windows give the extra room to live images. Resizing changes layout while retaining the existing image controls and video buffers.

## Start in simulation

Build with `dotnet build Axol.slnx -c Release`, then launch:

```powershell
.\scripts\Start-Controller.ps1 -Simulation
```

Connect explicitly. Simulation uses the existing local adapter, arm and camera processes; connection alone enables no motors. In Setup, confirm the workspace, enable arm holding, enter measured table coordinates, and explicitly prepare the policy/grippers. Initial gripper preparation may calibrate/open them.

Start the fine-tuned motion service with **Start fine-tuned model**, or `scripts/Start-PolicyServer.ps1`. Its health/model contract must identify `local-v1/iter_000001000`. Configure a separately running local Cosmos vision service with an OpenAI-compatible `/chat/completions` endpoint and structured JSON output. The initial completion settings come from the existing Cosmos configuration; subsequent task settings are independent. **Check local models** checks both services, including an uncertain-evidence vision probe. Both must pass before starting tasks. There is no cloud completion fallback. The simulator's green camera images cannot establish a real object-task success.

## Instructions, review and continuous execution

Sending text adds a pending card; it never starts motion. Set **Done when** and the run limit (default 120 seconds, range 1–600). The instruction is passed directly to the fine-tuned policy without automatic task decomposition. Move cards up to arrange a flow; **Start queued flow** authorizes the displayed pending sequence. Messages sent afterward remain pending for a later flow.

**Review each inference** is the default. The app captures synchronized views, binds them to robot-time measured pose history, infers, independently validates, and displays the trajectory. Play the complete current preview, then press **Execute this motion**. The robot verifies the exact plan ID and digest and consumes its playback receipt. Scrubbing or changing playback speed requires complete playback again. Motion completion prepares a new preview.

**Continuous** explicitly authorizes repeated inference and motion. **Start task** begins directly; **Preview first motion** adds a one-time playback/execution review before continuous execution. Playback itself grants no motion authority. Task cards carry current state and significant evidence rather than one message per inference.

Inference and isolated trajectory planning run alongside robot-local execution at 120 Hz. Only one validated replacement can wait for handoff. Quintic transitions preserve position, velocity and acceleration; elapsed prediction prefixes are discarded. Motion is retimed conservatively, with lookahead covering two measured inference/planning latencies plus stopping/transport margins. If a valid replacement cannot arrive in time, the validated path ends at rest. Invalid replacements use a bounded stopping path. Interrupted runs require Resume or a new Start, as appropriate.

Typing a subsequent prompt does not interrupt an authorized task. Manual keyboard driving still requires focus. Continuous tasks and explicit returns can continue unfocused/minimized while application heartbeats remain fresh. App exit, lost connections, stale cameras/telemetry, faults and Freeze revoke authority.

**Pause** retains the task and its authorized remaining flow, cancels predictions, and requests a controlled hold. **Resume** starts a new run from fresh views. Editing a paused card discards the previous run and returns the edited instruction to the composer.

## Persistent stop controls

**Freeze / Hold**, Escape (including text entry), and the tray's **Freeze / Hold** action cancel the run, outstanding predictions, pending replacement and return planning. The robot requests stationary wheels and holds measured arms/grippers with torque retained. Confirmation requires newer arm feedback and a stationary base; unavailable communication shows **Hold unconfirmed**. Repeated Freeze remains effective. No automatic restart follows. These software controls do not replace the physical emergency-stop circuit.

**Return to start & stop** uses only the explicitly selected saved pose in Setup. Capture/name a measured pose or select an existing one; selection never defaults automatically. Robot/model identity and Real/Simulation mode must match. Return stays disabled without a compatible selection, fresh enabled arms, a supported adapter or usable table geometry.

Pressing Return authorizes that operation: cancel the task, freeze, confirm holding, plan from fresh measured joints, independently validate, then execute. It moves both arms, preserves current gripper positions, and keeps the base/lift stationary. It never initializes motors, clears faults, releases an object, substitutes another pose, or reverses an old task trajectory. Joint, speed, acceleration, tracking, self/cross-arm collision and measured table checks apply. Failure holds and explains why; arrival displays **At start · stopped**. Freeze interrupts any stage.

## Local completion

The local vision evaluator checks fresh head and wrist views against **Done when** asynchronously, with one current request and no backlog. It returns structured visual evidence: in progress, completion candidate, uncertain or failed. A candidate requests a controlled hold and a second check from newly captured stationary views. Only stationary confirmation completes the card and advances the already authorized flow.

Uncertainty, occlusion, evaluator errors and expired limits produce **Needs attention**. No outcome is assumed successful. The workspace shows measured inference and completion-check times; slow or competing GPU work can cause conservative retiming or a hold. Live GPU performance and physical task success require commissioning on the actual system.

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
