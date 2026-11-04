# Continuous camera stream

Real Axol sessions capture four native 960x600 BGRA views once and encode a
1920x1200 HEVC mosaic on the Jetson NVENC engine. Head left/right occupy the top
row, wrists the bottom row. The stream targets 10 fps, reducing to 5 fps when
decoded-frame acknowledgment latency exceeds 600 ms. Five healthy seconds below
300 ms restore 10 fps. Encoder QP stays bounded to 20–24 to preserve detail.

The authenticated /stream WebSocket uses the separate camera SSH connection.
Each binary message contains a little-endian JSON header length, metadata, and
one Annex B HEVC access unit. Headers carry stream generation, frame identity,
per-camera source/sequence and SDK capture time converted from performance clock
to robot monotonic time. No B frames are enabled. Keyframes include codec headers
and occur every five frames. The sender retains at most two access units and
recovers at a keyframe after overflow. No motion authority travels on this socket.

The PC decodes once using a bundled FFmpeg LGPL runtime. Frame PTS binds pixels
to metadata. Decoded crops update stable image buffers outside Elmish. A stale
frame remains visible with an age label. Disconnect clears the images. Inference
selects a new complete frame within 150 ms cross-view skew from the local buffer.
The robot independently verifies source, stream/frame identity, freshness and
capture history before looking up measured joints at exposure time. Policy and
task previews, continuous/one-chunk tasks and completion checks share this source.
Pixel leases are bounded and stay outside Elmish. Legacy simulated feeds retain
the deterministic JPEG fixture transport.

Run `dotnet fsi scripts/Restore-VideoDecoder.fsx` before a clean build. The script
verifies the pinned runtime archive SHA256 before extraction. Start-Controller
runs this step automatically. App build/publish outputs include native decoder
DLLs and their license. The native FFmpeg source/build recipe is available at
https://github.com/BtbN/FFmpeg-Builds/tree/autobuild-2026-11-03-12-50 .

Validation includes real-bitstream decoding over WebSocket, frame-lease selection,
source-binding rejection, congestion hysteresis and the existing motion suites.
Hardware quality and network results are recorded separately after read-only
commissioning. No physical movement is performed by these checks.

Read-only rollout on 2026-11-03 verified all views and repeated task Preview.
The live run measured approximately 9–10 fps and 2.9 Mbps with zero blank image
transitions. A transient display gap approached one second during concurrent
local GPU work; the stale image remained visible and fresh frames recovered.
The local recorded-fixture comparison at HEVC QP22 changed prepared pixels by
0.249 RGB levels on average (maximum 2). Its largest model joint difference was
1.79 degrees and native gripper difference 0.0195. Repeated lossless inference
was identical in this sample. This is a one-fixture comparison, using PC NVENC.
The separate Jetson fixture upload was rejected by approval review, so these
figures do not certify the Jetson profile across scenes. See
`docs/benchmarks/video-stream-2026-11-03.json`.

Camera connection regression checks must cover both Debug and Release builds.
A Debug build previously emitted invalid IL for the socket-close error expression
inside the receive loop when its option pipeline was nested in the exception
constructor. Compute the close reason separately before raising the exception.
The packet bounds, cancellation, frame buffers and receive timing are unchanged.
This failure can leave the robot session Connected while the camera status
reports `Common Language Runtime detected an invalid program`; reconnecting alone
does not repair the affected binary. The recorded H.265 and legacy video tests
exercise this receive path without robot movement.
