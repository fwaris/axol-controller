# Continuous camera stream

Real Axol sessions capture four native 960x600 BGRA views once and encode a
1920x1200 HEVC mosaic on the Jetson NVENC engine. Head left/right occupy the top
row, wrists the bottom row. The stream targets 10 fps, reducing to 5 fps when
decoded-frame acknowledgment latency exceeds 600 ms. Five healthy seconds below
300 ms restore 10 fps. Hardware rate control targets 4 Mbps (CBR, 800 kbit VBV);
QP may vary to meet that budget. The earlier 20–24 QP ceiling is no longer used.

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

## Display liveness and recovery

The production native LiveKit H.265 RTP path is documented in
[LIVEKIT_H265.md](LIVEKIT_H265.md). Lifecycle transitions remain serialized, while
rendering and frame decoding read an immutable, atomically published snapshot
and bounded frame buffers directly. Neither frame consumption nor a UI refresh
waits synchronously for the lifecycle mailbox or one of its event subscribers.

Camera tiles include an advancing frame identity, refreshed once per second.
Every five seconds the existing bounded desktop logger records presented frames,
blank transitions, maximum presentation gap, and each view's identity and age.
It records no pixels or credentials. Enable Debug logging separately if additional
transport diagnostics are needed.

Three seconds of continuously fresh frames restore the consecutive video retry
budget. Later isolated link hiccups therefore do not consume a permanent lifetime
allowance. Three consecutive failures still stop the video job. Reconnection does
not renew motion authority, and stale or unsynchronized images remain ineligible
for inference. Tests cover a blocked lifecycle observer and five later recovered
link failures without replacing the video job or granting movement authority.

## Head camera low-light initialization

Preserve automatic exposure when `AEC_AGC` already reads `1`. A camera-only
experiment on 2026-11-09 reproduced a ZED X Mini low-light failure: opening the
camera at its native 30 fps produced mean luminance 86/255, but reapplying
`AEC_AGC=1` reduced it to 3/255 even though the SDK returned success. Resetting
the metering region and changing gamma did not recover it. With no setting
writes, eight subsequent samples stayed at 67–80/255. The wrist cameras did not
receive that reset and remained much brighter.

Head initialization now enables automatic exposure only when the camera
positively reports manual mode. Unknown settings are reported without writes.
It does not reset metering or gamma and does not apply display-only brightening;
preview and inference still consume the same pixels. One bounded diagnostic
file per camera records native luminance, initialization action, model, frame
rate and exposure controls. `-1` readbacks are SDK sentinels, not measured
microseconds or gain values. A successful control call alone is not proof of
correct photometry.

The matching desktop/adapter rollout was checked read-only with all three
camera feeds live. A 50-second check (25 diagnostic samples) measured the head
left view at 68–86/255, left wrist at 83–91/255 and right wrist at 87–98/255.
All three capture sequences advanced by 480 frames over the 48-second sample
span. Only `video_stream.py` changed in the deployed adapter; motion files and
authority limits were unchanged.

This corrects the artificial head/wrist disparity; the room still needs adequate
lighting for recognizable small objects and reliable depth. Low-light sensor
noise cannot be recovered into missing detail by increasing display brightness.

## Head grain and H.265 transport comparison

On November 10, matched frame-1 native/decoded captures measured head-left PSNR
41.82 dB over LiveKit and 41.86 dB over SSH. Each decoded mean luminance was about
one level below its native input. These are separate captures with their own
matched identities, not a byte-for-byte comparison of different live moments.
The LiveKit encoded bridge does not transcode H.265.

Hardware encoding the same retained mosaic with the old QP20–24 profile versus
the current CBR profile gave average head PSNR 42.28 versus 42.73 dB over twenty
repeated frames. This stationary-fixture test does not establish moving-scene
quality; it does show that reverting QP limits is not a demonstrated noise fix.

The native head image itself contained grain. A camera-only ISP test with
DENOISING=75 reduced temporal noise in the sampled dark gripper patch from 1.61
to 0.99 luminance levels (about 39%), while scene brightness stayed similar.
The qualified ZED X Mini head now requests that ISP setting once at startup;
the wrists, exposure, gamma and transport bitrate are unchanged. Both preview
and inference consume the filtered sensor pixels, without another app-side
temporal image buffer. SDK readback remains -1 despite accepting the command;
diagnostics distinguish the requested value from a confirmed numeric readback.

Explicit inspection exports always retain decoded frame 1 to match the robot's
native diagnostic cache, even if startup made that frame stale. The diagnostic
does not make stale frames eligible for inference. A delayed-first-frame
regression verifies the distinction.
