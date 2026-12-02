# Jetson named poses

Choose **Settings → Motion backend → Axol on Jetson**, save and reconnect over QUIC or LiveKit. Both older Jetson settings select this backend on reconnect. In the pose panel, **Preview** displays a trajectory and **Move** explicitly requests execution.

Move replans from measured joints, validates the new route on the Jetson, and passes the accepted plan to the local arm executor. The operator must request Move explicitly. A rejected direct path stays in hold. Stop, motion authority and tracking checks remain active. The backend supports named poses. Cosmos execution and lift-first/detour search remain outside its scope.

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
