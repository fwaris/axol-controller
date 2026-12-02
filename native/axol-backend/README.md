# Windows Rust backend

The Windows Release build packages the Rust worker and native numerics library alongside the controller. Cargo expects the standalone FsIK checkout in a sibling directory named FsIK. Build with the controller solution's .NET SDK and Rust 1.91.1 or compatible.

Regular Windows policy preview and task requests submit inference through a Rust worker over a current-user-only named pipe. Requests carry a version, correlation ID, controller settings and a binary prepared PNG. A completed worker and its HTTP client can be reused. Cancellation closes its process and discards the result. vLLM owns model execution. Rust performs bicubic resampling and reflection padding for RGB and BGRA inputs.

## Controller settings

Open **Setup → Controller backend settings** for inference timing, sampling, replay geometry and timing, the production numerics selection, and LiveKit installation and port settings. The model URL is the task workspace setting. **Setup → QUIC transport settings** controls camera admission, retention, keepalive and Windows stale/reconnect timers. Reconnect to apply transport configuration. Deploy the matching Jetson adapter for LiveKit bootstrap. The controller sends the selected UDP discovery port to the adapter. The SFU must listen on the selected ports.

## Production two-arm planning

Enable **Use Rust motion numerics**, save, and restart the controller to rebuild cached models. F# is the initial default. Both desktop task submissions and requests forwarded from Jetson use the selected backend. The native library runs in the Windows planning process. Rust performs bounded IK for both arms, evaluates robot frames and calibrated capsule and box distances, samples stationary-start sequential trajectories and their brake, and drives detour search for joint-space routes. The task path certifies SDK clearance between output samples. The controller supplies the model, pair policy, timing and solver parameters. F# owns task sequencing, retargeting, budgets and plan serialization. Jetson retains independent execution acceptance.

Replay identical measured joints, predictions and SDK scene through both implementations:

~~~powershell
dotnet run --project tests/Axol.Motion.TestHost -c Release -- benchmark tests/Axol.Motion.Tests/sdk-0237-motion-profile.json tests/Axol.Motion.Tests/short-cycle-progress-request.json
~~~

The benchmark warms each implementation, alternates the order across six measured runs, compares trajectory positions, velocities and accelerations, and reports median Windows planning time. Model loading, inference, transport and Jetson validation are outside that interval. Use compare instead of benchmark for one comparison. New desktop task recordings store planning-profile.json and planning-request.json together so the runner can reproduce the actual session scene and pair policy.

| Recorded request | F# planning | Rust-assisted planning | Result |
|---|---:|---:|---|
| Short-cycle progress | 522 ms | 372 ms | 961 samples, 8 s |
| IK-progress cup | 1,507 ms | 1,006 ms | 961 samples, 8 s |

Both implementations rejected the coordinated-retarget fixture for the same 3.474 mm finger-clearance shortfall. The motion tests also compare per-sample SDK clearance and exercise between-sample rejection.

## Single-hand read-only preview

~~~powershell
dotnet build src/Axol.Controller -c Release
src/Axol.Controller/bin/Release/net11.0-windows/Axol.Controller.exe --replay C:\path\to\recorded-cycle
~~~

Use --replay-live to invoke the configured local vLLM server with the recorded prepared image, sampling parameters and model contract. Both preview modes project the first predicted left-hand displacement into the measured robot frame and build a continuous translation at the observed orientation. The window has no robot session.

Compare every joint sample to FsIK using the controller's reference limits:

~~~powershell
dotnet fsi benchmarks/compare-rust-replay.fsx C:\path\to\recorded-cycle
~~~

Cycle 0364e5e3-069e-49bc-a86e-835cd5288510 yielded 580 samples over 4.825 seconds, with a largest absolute joint difference of 1.73e-15 radians. Five paired traces measured Rust at 0.617–0.643 ms and F# at 3.020–7.290 ms with different setup and JIT conditions. A separate live-model UI run measured 1,231 ms for the model request/response and 0.621 ms for this preview plan.
