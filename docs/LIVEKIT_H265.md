# Native LiveKit H.265 on Windows

The controller uses a standard LiveKit video track for the robot's pre-encoded
1920×1200 H.265 mosaic. Native `livekit_ffi.dll` handles RTP depacketization,
RTCP, jitter buffering and decoding. There is no custom SIPSorcery peer or
encoded-video data-channel path in the production configuration. Control,
metadata and bulk traffic still use LiveKit data channels. All participants now
join one session-scoped room, retaining independent connections for control,
media and bulk; see [transport topology](LIVEKIT_TRANSPORT.md). QUIC is deferred.

`Livekit.Rtc.Dotnet` **0.1.7-axol.4** packages FFI 0.13.4, pinned Rust source
`88705b15086ecbe2c26ee91ede6203f974a0fc62`, WebRTC `webrtc-a545de4`, and the
Windows decoder factory additions under `native/livekit`. The decoder uses
software HEVC decoding from the same pinned LGPL FFmpeg 9 runtime already
shipped in the application's `video` directory. It advertises H.265 only when
that runtime loads. No DLL in the Windows/system directories is replaced.
This change does not add a Windows H.265 encoder or change robot motion checks.

The managed binding now retains a cloned native `FrameMetadata` on each
`VideoFrameEvent`. Publishing explicitly negotiates timestamp, frame ID and
user-data features. The native metadata carries a generation UUID and SHA-256
of the exact capture header. That small header travels separately through the
same authenticated LiveKit room. The app pairs pixels by generation/frame ID
and verifies the digest, never by arrival order or a guessed timestamp. Pending
storage is bounded to two decoded frames and 32 headers. Native decoded BGRA
is passed locally to the existing display/inference preprocessing; raw pixels
never cross the robot network. Missing metadata fails closed.

RTP delivery keeps the camera encoder running through dropped frames so the
next periodic keyframe can recover the decoder. Camera acknowledgements still
measure actual desktop receipt for clock proofs and 10→5 fps congestion tuning;
local publication acceptance is never treated as desktop delivery. Ordered SSH
and older explicit transport tests retain their existing receipt window.

## Rebuild

Use Visual Studio C++ x64 tools, CMake/Ninja, Rust **1.97.1**, libclang **18.1.1**,
and official protoc **30.2**. The isolated build root defaults to
`D:\s\axol-native`; source is fetched into ignored `temp/lk`. Keep these outside
OneDrive. Install Rust with `CARGO_HOME=D:\s\axol-native\cargo` and
`RUSTUP_HOME=D:\s\axol-native\rustup`, without changing the machine PATH.
The isolated camera-test venv can supply libclang with
`artifacts/livekit-venv/Scripts/python.exe -m pip install libclang==18.1.1`.
Extract the official `protoc-30.2-win64.zip` into `temp/native-tools/protoc`.
Restore the SHA-pinned FFmpeg headers/runtime with
`dotnet fsi scripts/Restore-VideoDecoder.fsx` if missing.

Run `scripts/Build-LiveKitNative.ps1`. It verifies the source commit, applies
the checked-in patch, copies the decoder sources, builds with `--locked`,
packages the managed binding, and writes a native SHA-256 manifest under
`artifacts/livekit-packages`. The upstream .NET archive/native package are also
hash-pinned by `Build-LiveKitBinding.ps1`. Changed native code requires a new
package version. Bulk upstream source and binary artifacts stay outside Git.
Retain LiveKit's Apache license and the supplied FFmpeg LGPL notices.

`LK_FFMPEG_DIR` is an explicit test override; normal application builds locate
`video` relative to the loaded native DLL, including NuGet's
`runtimes/win-x64/native` layout.

## Verification

An isolated local SFU test published the recorded H.265 fixture using the native
Python SDK and consumed it through the production .NET Room/VideoStream path.
Thirty decoded frames retained exact capture identity. Compared with the
existing FFmpeg BGRA decode of the same frame, mean absolute byte difference
was **0.561/255**, p99 **2**, maximum **3** (libyuv colour conversion rounding).
No re-encoding occurs. Pairing, malformed provenance, bounded queues and
publisher rejection are covered by F#/Python regression tests.

Reconnection, missing metadata and codec mismatch end the media session rather
than selecting VP8, a custom RTP peer or a video data-channel fallback. Test
fixtures use isolated rooms and no robot motion. Real-camera rollout is
read-only; motor authority, observation freshness, tracking checks, watchdogs
and the configured remote authority budget are unchanged.

Live read-only verification on 2026-11-11 also passed after reconnecting the
updated desktop and robot bridge. The final diagnostic explicitly reports
`transport=native_livekit_h265_rtp`, 10 fps and a trusted capture clock. One
50-second sample received 441 frames including startup, with current frame-age
upper estimate 289.9 ms and maximum 462.7 ms. These are image-age measurements,
not a network RTT percentile. `local_delivery_bytes` counts decoded BGRA within
the PC and must not be interpreted as network bitrate. No arm/base movement was
requested. Inference Preview was unavailable because the configured motion-model
endpoint at 127.0.0.1:8010 was offline.

Validation: all **563 F# tests** passed; Python ran **558 tests**, with **541
passed and 17 skipped**. The benchmark consumer and Debug/Release app builds
passed, along with Fantomas and `git diff --check`. The final affected transport
regressions also passed after the diagnostics-only field rename.
