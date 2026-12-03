# Jetson named poses

Choose **Settings → Motion backend → Axol on Jetson**, save and reconnect over QUIC or LiveKit. Both older Jetson settings select this backend on reconnect. In the pose panel, **Preview** displays a trajectory and **Move** explicitly requests execution.

Move replans from measured joints, validates the new route on the Jetson, and passes the accepted plan to the local arm executor. The operator must request Move explicitly. A rejected direct path stays in hold. Stop, motion authority and tracking checks remain active. For Cosmos execution select a Continuous task, configure a streaming Cartesian policy endpoint and enable the table height in Setup. Windows sends observation-bound dual-tool alignments and jaws. On the Jetson the Rust worker resolves each row from the preceding joint configuration. The SDK adapter retimes the chunk under the negotiated limits and checks the swept arm and gripper geometry against the configured tabletop before the executor can accept it. During motion, a new observation can produce a successor tied to that parent. A missed handoff leaves the accepted stop in effect. The table height is controller supplied. The service does not infer it from the cameras.

## Build and reproduce on Windows

Run these commands from the controller checkout.

```powershell
rustup target add aarch64-unknown-linux-musl
./scripts/Build-JetsonPlanner.ps1
dotnet build src/Axol.Controller -c Release
dotnet fsi scripts/Test-JetsonPosePreview.fsx quic
dotnet fsi scripts/Test-JetsonPosePreview.fsx livekit
```

The test scripts select preview-only mode, acquire a disarmed session and restore the previous service on exit. They preview from measured joints with an explicit clear-scene override, request four exposure-tagged images and observe operator video for 35 seconds.

## Hardware preview measurements, 2026-12-02

Each transport completed three read-only previews of 38,445 samples. Times are medians. Video gaps are between fresh head frames observed on the workstation.

| Transport | Jetson planning | Jetson validation | Video gap p95 | Longest video gap | Reconnect attempts |
| --- | ---: | ---: | ---: | ---: | ---: |
| TMO-teleop (QUIC) | 0.450 s | 7.481 s | 277 ms | 929 ms | 0 |
| LiveKit | 0.459 s | 7.539 s | 249 ms | 14.547 s | 2 |

SDK collision checks took 4.3–4.4 seconds. Action and trajectory checks took 2.5–2.6 seconds. These measurements exclude command transport. Uninterrupted LiveKit video under simultaneous load remains unqualified.
