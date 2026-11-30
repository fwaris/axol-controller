# Axol direct QUIC peer

The Windows x64 and Linux ARM64 peers use the tmo-teleop v2 fixed-address peer API. Each endpoint authenticates its partner against a CA and an out-of-band SHA-256 DER certificate fingerprint. No broker process, session grant, renewal timer, or broker signing key is required. Stop both endpoints before changing a certificate or its pin. The application continues to own motion authorization and watchdogs.

Build with the November 24 pinned-peer SDK release using the local target's compiler and Cargo toolchain. The build verifies the archive digest and uses its Cargo.lock. Windows uses the provided MsQuic headers and DLL. On Jetson supply MsQuic 2.6.3 headers and libmsquic.so.2 built for the installed JetPack userspace.

    python build.py robot-client-win-x64.zip out
    python3 build.py robot-source-portable.zip out --msquic /absolute/path/to/msquic

For each host copy the **peer** object from the SDK's jetson-pinned.json or windows-pinned.json to a private profile containing only that object. Set its own bind address, its partner's fixed address, local certificate paths, the remote fingerprint, and a writable native log. The Axol registry is embedded from channels.json. A mismatched registry fails connection setup. The peer starts with its profile path as its sole argument. Linux needs the output directory on LD_LIBRARY_PATH. The robot listener starts first.

A supervisor uses binary stdin/stdout. Each 8-byte little-endian header comprises a one-byte kind, two-byte channel ID, one-byte recovery flag, and four-byte payload length. Kind 1 carries one channel record. The supervisor waits for kind 2 (ready) before sending input. Kind 3 carries SDK diagnostics. EOF ends the session. The maximum IPC record is 512 KiB and individual channels have smaller caps. Reliable sends retry within bounded per-channel queues. If the 16-record supervisor output queue fills, the peer holds one more record and allows up to 200 ms for space. It continues polling outbound commands during that interval. A sustained output stall ends the session. The parent must handle process failure explicitly. Writing a packet to stdin does not acknowledge delivery or authorize execution.

Run the two-process Windows regression with Python 3.11+ and cryptography:

    python smoke.py out/axol_peer.exe --seconds 125

It creates a temporary CA and endpoint identities, checks both directions using pinned mutual TLS, and deletes its test credentials on exit. The loopback and two-host synthetic trials use no camera or motor adapter.

## Install the paired controller and Jetson endpoints

Windows reads its executable, MsQuic DLL and peer.json from %LOCALAPPDATA%/Axol.Controller/quic. The Jetson supervisor uses ~/.local/share/axol-controller/quic for axol_peer, libmsquic.so.2, libaxol_policy_guard.so and peer.json. Place each target's native build outputs there. The build includes a manifest with SDK, channel registry and native output digests. Keep the certificate directory private to the endpoint owner.

With Python and cryptography available, run the following on each endpoint, replacing DIRECTORY with its directory above:

    python configure.py DIRECTORY identity

Exchange only identity.pem over the controller's host-key-verified SSH connection. Confirm each printed fingerprint against the partner's certificate. Then run one pair command on each machine:

    python configure.py DIRECTORY pair windows WINDOWS_IP JETSON_IP jetson-public.pem JETSON_PIN
    python3 configure.py DIRECTORY pair jetson JETSON_IP WINDOWS_IP windows-public.pem WINDOWS_PIN

Identities are valid for one year. Provision new identities while disconnected when rotating credentials. Pairing grants no motor authority. Select tmo-teleop in the disconnected controller Setup screen. The SSH supervisor starts one Rust peer and a local adapter bridge during Connect and restores the prior service on Disconnect. QUIC has no TCP fallback. The existing SSH and LiveKit selections remain available.

For the task path, the Jetson supplies frame-bound state and an immutable planning context. Windows sends the packed trajectory and its planning-request evidence together so the independent SDK validator can verify both the digest and motion limits. A successful upload is distinct from a validated or adopted chunk. The native Rust observation gate is single-use and rejects expired, replayed and superseded offers. Physical SDK acceptance, timed motor dispatch and hold remain in the installed adapter until hardware parity is established.

The first message on a QUIC task-plan stream contains the complete trajectory upload. The robot budgets up to 20 seconds for transfer, reduced by the observation age and the existing execution reserve. It checks observation, authority and handoff validity after reassembly. A local task socket closing during a late upload ends that logical stream. Other streams continue on the same connection.

## Read-only commissioning on November 24, 2026

The Windows x64 controller and Jetson ARM64 peer connected over Tailscale using pinned mutual TLS. Isolated adapters completed 100 synthetic observation and chunk exchanges. A separate route test verified a 170,000-byte binary task-plan round trip, reverse planner forwarding, and delivery of increasing fragmented video frames.

With the physical robot in a supervised read-only session, Windows decoded three successive frame sets containing the head, left wrist and right wrist views at 960 × 600 per view. The arm status reported physical hardware, disabled motors and zero measured joints. The installed SDK 0.2.48 refused the saved 0.2.43 wrist reference and reported an ambiguous right WRIST_3 reading near an end stop. The controller disconnected and the host reported axol.service active. No physical trajectory was submitted or started.

Physical joint and camera alignment, shadow trajectory validation, tracking, dispatch jitter, Stop latency and continuous handoff margins still require hardware qualification after the wrist reference is resolved. Synthetic payload timings do not establish those margins. SSH and LiveKit migration to a common Rust execution owner is deferred pending that qualification.

## Tune camera delivery

Edit `%LOCALAPPDATA%\Axol.Controller\quic\camera.json` on Windows while disconnected, then connect again. The controller sends the effective channel and keepalive settings to the Jetson over the authenticated session bootstrap. Both updated peers must be installed once. Subsequent edits take effect on reconnect. To select a named profile when launching the controller, set `AXOL_QUIC_CAMERA_CONFIG` to the full path of an existing JSON file. A missing explicitly selected profile is an error. Each field is optional. An absent file or an empty JSON object uses these defaults.

| Field | Default (ms) | Meaning |
|---|---:|---|
| `admissionMs` | 150 | Maximum time a video fragment can wait for admission. |
| `retentionMs` | 400 | Maximum sender repair time measured from fragment generation. |
| `partialTimeoutMs` | 400 | Receiver limit for an incomplete video record. |
| `keepAliveMs` | 1000 | MsQuic keepalive interval for the peer connection. Accepts 100�4000 ms. |
| `staleAfterMs` | 3000 | Mark the Windows preview stale while continuing the same frame read. |
| `reconnectAfterMs` | 10000 | Cancel a silent read and enter the existing video reconnect path. |

All other intervals accept whole milliseconds from 1 to 60000. The stale threshold must be at most the reconnect threshold. Unknown or invalid settings fail configuration validation. For example, to try a longer repair window, save this complete file:

```json
{ "retentionMs": 600, "partialTimeoutMs": 600 }
```

These settings govern QUIC media delivery and connection liveness. Policy observation age checks and operator authority use their existing independent deadlines.

### Compare settings on Axol

With the controller disconnected and the robot available, run the read-only benchmark from the controller repository. It uses the saved SSH credentials, takes temporary camera ownership, and calls the normal session shutdown to restore the previous service.

```powershell
dotnet build src/Axol.Controller -c Release
dotnet fsi scripts/Test-QuicCameras.fsx 90
```

The test samples fresh decoded head frames on Windows and records how often all three views are available. The frame-gap percentile measures visible stalls. The age percentile is the controller's estimate for frames it actually received and can look good even when many frames are missing.

On November 25, 2026, three 90-second physical trials used the same Windows�Jetson pair. Each trial restored `axol.service`. The defaults trial used an absent configuration file.

| Profile | Admission / retention / partial (ms) | Keepalive (ms) | Stale / reconnect (ms) | Fresh head frames | 95th percentile gap (ms) | 95th percentile age (ms) | Reconnects |
|---|---|---:|---|---:|---:|---:|---:|
| Previous timings | 60 / 150 / 150 | 1000 | 3000 / 3000 | 224 | 1220 | 336 | 0 |
| Defaults | 150 / 400 / 400 | 1000 | 3000 / 10000 | 799 | 188 | 389 | 0 |
| Longer repair window | 200 / 650 / 650 | 750 | 3000 / 10000 | 836 | 187 | 384 | 0 |

A fourth 90-second run using the installed editable default profile and the benchmark above recorded 727 fresh three-view samples, zero reconnects, a 232 ms 95th-percentile gap and a 384 ms 95th-percentile frame age.

An isolated trial on the same link offered 200 fragmented frame envelopes per profile, with 110 KB keyframes every fifth frame, 35 KB dependent frames, and a deliberate 4.2-second sender pause. The defaults and longer-window profiles each delivered 195 complete envelopes, reported stale once and recovered on the original stream with zero read deadlines. The previous profile delivered zero complete envelopes and reached eight read deadlines. The synthetic receiver counted deadlines on the existing socket to keep the offered workload identical. These were transport envelopes, not decoded camera images. The profile comparison does not isolate the effect of keepalive from the other timing changes.

## Planner traffic and arm authority

The Windows and Jetson supervisors use the AXOL-QUIC-2 session binding. Windows allows two outstanding desktop-to-Jetson bulk fragments across the reverse planner and trajectory channels. Jetson returns a one-byte receipt (0xAC) on reliable channel 10 when its bulk dispatcher dequeues a fragment. The receipt grants space for another fragment. Trajectory validation and adoption use separate application messages. This window keeps a large planner response from filling the shared native input pipe ahead of arm-authority traffic. The robot continues to enforce its configured authority deadline.

The November 25 Table Ready investigation reproduced authority starvation with a 4 MiB synthetic planner response. Before flow control, the Jetson observed a 965 ms gap between authority packets against a 500 ms watchdog. The recorded VR-to-splayed-Table-Ready simulation passed independent acceptance. With the two-fragment window, the Jetson verified the resulting 2,029,663-byte compressed response byte-for-byte in three replays with concurrent synthetic camera traffic. Maximum observed authority gaps were 179, 158 and 123 ms. These measurements are for the tested link and do not qualify physical motion or guarantee a network deadline.

To exercise a short supervisor read stall on loopback, run the smoke test with `--receiver-pause-ms 80`. It sends 80 ordered 8,004-byte records while the desktop reader pauses, checks every payload, then checks bidirectional traffic on the same connection.
