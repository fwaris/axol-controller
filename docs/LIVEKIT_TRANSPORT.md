# LiveKit transport over Tailscale

The current default uses `data_v1`: the original length-prefixed H.265 access
units and capture metadata travel as reliable 8 KiB fragments on the separate
media WebRTC room. The existing two-frame camera receipt window bounds delivery
and supplies backpressure. The PC decodes the original bitstream once for
display and inference. There is no transcoding or per-inference image transfer.
Control and bulk retain their separate room connections. Reliable video delivery
can stall on packet loss; image-age/skew guards and adaptive 10-to-5 fps behavior
remain in place. This is a WebRTC data bridge, rather than RTP video publication.

The retained optional `rtp_v1` experiment had a startup problem: the initial
`LocalTrackPublication.mime_type` can be empty for a non-simulcast
publication before SDP negotiation. Treating that as an incompatible codec
closed the media worker and then the whole session during the November 9
read-only check. Pending metadata is now allowed; an explicit incompatible
MIME is still rejected. The robot requests the pinned pre-encoded H.265 backend
and the experimental desktop encoded peer accepts only H.265. Successful decoded frames and
their capture metadata verify the full media path, rather than an empty early
publication field. See the upstream [publication sequence](https://github.com/livekit/rust-sdks/blob/main/livekit/src/room/participant/local_participant.rs).

Select **Setup → Live transport → LiveKit · H.265 over Tailscale** while disconnected, save, then Connect. Connect remains read-only. **SSH tunnels** is the rollback option; transport changes require disconnecting and never restore movement authority.

The first rollout uses a local LiveKit SFU on the desktop PC. Signaling uses TCP 7880; media/data advertise the PC's Tailscale address with UDP 7882 and ICE/TCP 7881. ICE/TCP is needed when the native client cannot complete UDP connectivity, including the observed local-desktop join failure. Enabling it reduced the isolated room join from an 18-second timeout to 0.26 seconds on this workstation. This is a startup measurement, not a motion or network-latency percentile. No separate STUN/TURN service, public relay, Redis or cloud account is required. Host ICE carries the connection. The native clients' fallback public STUN list is overridden with the existing private SFU address; there is no dependency on that address answering discovery requests. ICE itself still uses STUN connectivity checks. Tailscale may use its own DERP relay, so WebRTC does not guarantee lower underlying network latency.

```mermaid
flowchart LR
    C[Desktop app] <-->|WebRTC data: control and authority| S[Local LiveKit SFU]
    C <-->|WebRTC data: planning and bulk| S
    S <-->|Three isolated room connections| R[Robot LiveKit workers]
    R <-->|Authenticated loopback protocols| A[Existing robot adapters]
    A -->|Encoded H.265 mosaic| R
    S -->|WebRTC media data: bounded H.265 packets| B[Encoded receive bridge]
    B --> F[Existing FFmpeg decoder]
    F --> V[Camera tiles and timestamped inference buffer]
    C <-. SSH bootstrap, deployment and shutdown .-> A
```

Control, media and bulk each have a separate SDK connection/room. Commands retain their existing session tokens, epochs, deadlines and acknowledgements. Authority updates use bounded non-retransmitted packets; application handshake messages use reliable delivery. Bulk messages are fragmented into 8 KB packets, with a 32 MB message bound and bounded reassembly. A peer-ready handshake prevents data arriving before authenticated participant registration.

SDK reconnect, participant loss or bridge failure ends the connection lifetime. Explicit reconnect and motion reactivation are required. Independent heartbeats, configured remote-link tolerance, robot-local watchdogs, tracking limits and trajectory validation are unchanged. Robot workers import no motor drivers and cannot mint movement authority. SSH still owns supervised startup/shutdown and service restoration, but it carries no regular video/control/planning payload in LiveKit mode.

## Preserving H.265

The packaged .NET libwebrtc decoder does not advertise H.265. The default data
bridge passes encoded access units directly to the existing FFmpeg decoder.
The optional RTP experiment retains a SIPSorcery receive-only subscriber.
Neither path substitutes VP8 or re-encodes camera images.

Data mode preserves capture metadata in the original frame envelope; RTP mode
uses UUID-tagged H.265 SEI metadata. Frame generation, camera identities,
sequences and robot capture times remain intact. Missing/ambiguous metadata
cannot become an inference observation. Backlogs are bounded; a slow receiver
resumes at a recovery keyframe and retains the last display image through gaps.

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

The robot installer creates an isolated `~/.local/share/axol-controller/livekit-venv` (`livekit==1.2.1`, `websockets==15.0.1`) and uploads the pinned ARM64 FFI runtime. It does not update the installed Almond SDK. The FFI override supports the retained RTP experiment because the older native runtime bundled with Python 1.2.1 did not correctly publish pre-encoded H.265. RTP mode rejects an explicitly incompatible published MIME; the default data mode does not publish a video track.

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
