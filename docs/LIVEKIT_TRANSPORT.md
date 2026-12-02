# LiveKit transport over Tailscale

All controller traffic now joins **one session-scoped LiveKit room**. Control,
media and bulk retain distinct participants/connections and explicit destination
identities. The desktop's native video subscriber is a fourth desktop participant;
with three robot workers this gives seven participants in one room. This reduces
room management, not the number of peer connections. Independent queues and
connections keep bulk reliability from sharing the control send gate.

The default video uses **`rtp_v1` with native LiveKit H.265 decoding**. The robot
publishes its pre-encoded mosaic as a normal video track, and the patched Windows
`livekit_ffi.dll` receives and decodes it through .NET `Room` / `VideoStream`.
There is no custom RTP/signaling peer or video-over-data fallback in production.
The source, package versions, reproducible build and test results are documented
in [Native LiveKit H.265](LIVEKIT_H265.md).

Capture generation, frame ID and a SHA-256 header binding travel as negotiated
native frame metadata. Only the matching small capture header uses a reliable
data channel; encoded video uses RTP. Pending pixels/headers are bounded and
never paired by arrival time. Preview and inference share the decoded stream,
with no per-inference image transfer. Clock proofs, image-age/skew guards and
adaptive 10-to-5 fps behavior remain in place. Existing explicit legacy tests
retain `data_v1`; it is not selected automatically or used as a codec fallback.

An initial publication MIME can be empty before negotiation. Pending metadata
is allowed; an explicitly incompatible MIME or missing native capture identity
ends the media session. No H.264/VP8 substitution is permitted.

Select **Setup → Live transport → LiveKit · H.265 over Tailscale** while disconnected, save, then Connect. Connect remains read-only. **SSH tunnels** is the rollback option; transport changes require disconnecting and never restore movement authority.

The first rollout uses a local LiveKit SFU on the desktop PC. Setup → Controller backend settings selects the installed SFU and its signaling TCP, media UDP and ICE TCP ports. The defaults are 7880, 7882 and 7881 respectively. Both endpoints receive the selected media discovery port during session setup. ICE/TCP is needed when the native client cannot complete UDP connectivity, including the observed local-desktop join failure. Enabling it reduced the isolated room join from an 18-second timeout to 0.26 seconds on this workstation. This is a startup measurement, not a motion or network-latency percentile. No separate STUN/TURN service, public relay, Redis or cloud account is required. Host ICE carries the connection. The native clients' fallback public STUN list is overridden with the existing private SFU address; there is no dependency on that address answering discovery requests. ICE itself still uses STUN connectivity checks. Tailscale may use its own DERP relay, so WebRTC does not guarantee lower underlying network latency.

```mermaid
flowchart LR
    C[Desktop app] <-->|WebRTC data: control and authority| S[Local LiveKit SFU]
    C <-->|WebRTC data: planning and bulk| S
    S <-->|One room, independent participant links| R[Robot LiveKit workers]
    R <-->|Authenticated loopback protocols| A[Existing robot adapters]
    A -->|Encoded H.265 mosaic| R
    S -->|H.265 RTP video track| B[Native LiveKit VideoStream + H.265 decoder]
    R -->|Small capture headers via SFU| B
    B --> V[Camera tiles and timestamped inference buffer]
    C <-. SSH bootstrap, deployment and shutdown .-> A
```

Control, media and bulk use separate SDK participant connections inside the same room. Commands retain their existing session tokens, epochs, deadlines and acknowledgements. Authority updates use bounded non-retransmitted packets; application handshake messages use reliable delivery. Bulk messages are fragmented into 8 KB packets, with a 32 MB message bound and bounded reassembly. A peer-ready handshake prevents data arriving before authenticated participant registration. Bootstrap version 2 explicitly negotiates `single_room_separate_links_v1`; the supervisor binds the room name to its session and verifies each worker joined that same room. Old topology bootstraps are rejected before service ownership is claimed. Topic names do not grant command authority: receivers still enforce the exact sender identity and permitted lane routes.

SDK reconnect, participant loss or bridge failure ends the connection lifetime. Explicit reconnect and motion reactivation are required. Independent heartbeats, configured remote-link tolerance, robot-local watchdogs, tracking limits and trajectory validation are unchanged. Robot workers import no motor drivers and cannot mint movement authority. SSH still owns supervised startup/shutdown and service restoration, but it carries no regular video/control/planning payload in LiveKit mode.

## Preserving H.265

The patched native Windows decoder factory advertises and decodes H.265 using
our pinned LGPL FFmpeg runtime. The app consumes decoded BGRA through standard
LiveKit VideoStream; the Jetson's original encoded video is never transcoded.
Native frame metadata plus its hashed capture header preserves generation,
camera identities, sequences and robot capture times. Missing or mismatched
provenance cannot become an inference observation. VideoStream and local
presentation queues are bounded; native WebRTC handles RTP recovery and the
UI retains the last display image through brief gaps.

On camera startup, the head stereo pair preserves already-enabled automatic exposure/gain without resetting metering. The qualified ZED X Mini requests ISP denoising 75. No software brightening is applied: display and inference receive the same sensor pixels. Camera workers keep one latest `camera-<slot>-diagnostics.json` file per assigned slot beside the deployed adapter. These bounded files record supported exposure/gain settings and native luminance every two seconds, plus before/after head initialization settings, so dim capture can be distinguished from encoding/display problems. Unsupported camera controls are reported without stopping otherwise healthy video.

Read-only brightness verification on 2026-11-09 compared the same generation/frame 1 before encoding and after FFmpeg decoding. Head-left mean luminance was 90.75/255 native versus 89.71/255 decoded (42.57 dB PSNR); head-right was 91.99 versus 90.88 (42.35 dB). The sampled head image was clear after reopening with full-frame automatic metering. Automatic exposure had already been enabled in the saved device state, so these results do not establish that manual exposure caused the earlier dark/noisy image. The paired measurements rule out substantial darkening in that H.265 encode/decode path. This one-shot diagnostic used the explicit SSH camera transport, not a LiveKit performance trial, and issued no movement or motor-enable commands.

## Installation

Run from `D:\s\repos\axol-controller`:

```powershell
./scripts/Build-LiveKitBinding.ps1
dotnet build src/Axol.Controller/Axol.Controller.fsproj -c Release
./scripts/Start-LiveKit.ps1
dotnet fsi scripts/Install-RobotLiveKit.fsx
```

The first script builds `Livekit.Rtc.Dotnet 0.1.7-axol.2` from the SHA256-pinned upstream 0.1.7 archive. Its only source change exposes the FFI's existing `RtcConfig` option so the app can override public discovery defaults. Native FFI 0.13.4 binaries remain unchanged. The generated package feed and source extraction are ignored artifacts; no bulk binary is committed. Upstream license remains Apache-2.0.

`Start-LiveKit.ps1` installs the pinned Windows SFU into `D:\s\axol-runtime\livekit`. Its default loopback mode is for local testing; stop that test server before first connecting through Tailscale. The app starts a Tailscale-bound managed server automatically. Configuration and API secrets have a user-only Windows ACL. Per-session robot tokens travel over authenticated SSH stdin, never command-line arguments or normal logs.

The robot installer creates an isolated `~/.local/share/axol-controller/livekit-venv` (`livekit==1.2.1`, `websockets==15.0.1`) and uploads the pinned ARM64 FFI runtime. It does not update the installed Almond SDK. The FFI override supports pre-encoded H.265 publication. The Windows package is 0.1.7-axol.4; the ARM64 FFI remains the pinned upstream 0.13.4 binary. RTP mode rejects an explicitly incompatible published MIME and requests timestamp/frame-ID/user-data metadata features.

Planner forwarding keeps 8 KiB blocks in a bounded 1 MiB inbox. This permits
normal reliable-data bursts while the consumer wakes; the former four-message
inbox rejected a valid 100 KiB reply after ICE/TCP was enabled. Control channels
retain their existing bounds. Authority clock replies use one latest-value slot:
obsolete acknowledgements can be coalesced without dropping or reordering motion
commands. The receiver still requires increasing acknowledgement sequences and
enforces the existing movement-authority deadline. Encoded video queue overflow
discards dependent frames until a recovery keyframe instead of ending the
control session. An isolated test now round-trips 100,000 binary
bytes unchanged and makes six disarmed simulated control connections. Bridge
failures log the purpose, operation and a fixed error code; arbitrary exception
text, bearer URLs and image payloads are excluded.

For a future external SFU, keep the same application framing, identities and authority checks. Endpoint provisioning, TLS and scoped token delivery should be configured together with that SFU's STUN/TURN services; this first version deliberately restricts bootstrap endpoints to Tailscale/loopback.

## Verification

Local checks cover exact binary transfer, repeated read-only channel lifetimes, bounded framing, malformed fragments, route isolation, metadata round trips and H.265 decode through the actual receive bridge. Run the complete F# and Python suites plus the benchmark build as described in the README. On the real robot, verify read-only connection, live cameras and task Preview before any operator-supervised movement trial.

On 2026-11-09, the matching desktop and adapter stayed connected through more
than 2,300 encoded frames, with all three camera tiles reporting Live. The live
cup-task Cartesian Preview resolved 30 of 32 targets and passed complete joint
trajectory validation. The arm channel remained `ReadOnlyArms`, epoch 1. This
checks transport and read-only planning; no motors were enabled or movement
started, and it does not establish manipulation success or a latency percentile.

## Single-room verification (2026-11-11)

The isolated native integration test audited exactly one room, seven participants
and one H.265 track. It round-tripped 2,000,000 bytes unchanged while 33 native
decoded frames and simulated disarmed control were active. Three repeated
read-only control reconnects succeeded. The purpose-route and sender checks,
500 ms remote authority budget, independent heartbeats, robot-local feedback,
tracking, collision and watchdog checks are unchanged. Separate participant
connections do not reserve network bandwidth; congestion can still cause a
controlled stop at the configured deadline.

This follows LiveKit's [room/participant/track model](https://docs.livekit.io/intro/basics/rooms-participants-tracks/).
Consolidating the seven participants into fewer connections would be a separate
change to scheduling, congestion and failure isolation, and is not implied by
using one room.

The matching live app/adapter also passed a read-only server audit: one active
Axol room, seven participants (two control, two media, two bulk and one native
video subscriber) and one H.265 track. Live video remained at 10 fps through a
fresh Cartesian Preview; its bounded preview trajectory passed full validation
and execution remained disabled. A representative 119-second camera diagnostic
had 1,125 frames including startup, a trusted capture clock, 312 ms current
image-age upper estimate and 477 ms maximum. These are frame-age measurements,
not RTT or movement-authority percentiles. No physical movement was requested.

Final validation for this topology: **564 F# tests passed**. Python ran **560
tests**, with **543 passed and 17 skipped**. The benchmark consumer and matching
Debug/Release builds passed; Fantomas and `git diff --check` were clean. The
updated adapter was deployed by the standard authenticated bootstrap and the
app was left connected read-only with a validated Cartesian Preview.
