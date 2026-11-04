# Fine-tuned policy serving latency — 2026-11-02

These measurements preceded the gateway removal. Current serving is [direct F# → vLLM](POLICY_SERVING.md); the gateway numbers below are retained as historical evidence.

The running vLLM-Omni service returns a warm action chunk in roughly **1.3 seconds
of reported model inference** and **1.5 seconds through the app gateway** on this
RTX 5090 Laptop GPU. The earlier approximately 4.5-second gateway smoke result
should not be used as a steady-state latency baseline.

## Current measurements

Measured on November 2, 2026, at approximately 09:51–09:53 EST. Each HTTP path
used one first-observed request followed by 20 sequential warm requests.

| Measurement | Warm mean | Warm p50 | Warm p95 | Warm maximum |
|---|---:|---:|---:|---:|
| vLLM-reported `inference_time_s`, direct requests | 1.285 s | 1.289 s | 1.305 s | 1.314 s |
| Direct vLLM HTTP, port 8009 | 1.470 s | 1.461 s | 1.548 s | 1.553 s |
| App gateway `/predict`, port 8011 | 1.505 s | 1.507 s | 1.539 s | 1.541 s |

The first observed direct request took **2.158 s**; the first
observed gateway request took **4.595 s**. These were excluded
from warm statistics. The model server was already running and was not restarted,
so these are not measurements of a full cold model/container startup. The slower
first gateway request is consistent with initialization/warm-up overhead, but its
components were not individually profiled.

All **42 requests** succeeded and returned **32 × 16 finite action values**.
Percentiles use nearest rank; p95 from 20 warm samples is an estimate rather than
a long-run latency guarantee. HTTP times include polling, response transfer and
client output validation; server-reported inference is a separate measurement.

## Conditions and reproducibility

- GPU: NVIDIA GeForce RTX 5090 Laptop GPU, 24,463 MiB total memory.
- Both `axol-policy-preview` and `cosmos3-edge-axol` were loaded; observed total GPU
  memory usage was approximately 19,000 MiB. The benchmark sent no completion
  requests, so it does not measure interference from active completion inference.
- Versions: vLLM 0.30.0, vLLM-Omni 0.30.0, PyTorch 2.13.0+cu130,
  Diffusers 0.40.0, Transformers 5.14.1.
- Checkpoint contract: `local-v1/iter_000001000`, Axol domain 33, native 16-channel
  input state, 32 future actions, 16 denoising steps, guidance 1.5, flow shift 5,
  seed 42. No faster sampling settings were substituted for the app defaults.
- Fixed archived training example: episode 12/frame 356. Direct requests reused
  the prepared 320×192 image and recorded state/prompt in the archived
  `vllm-policy/request.json` and `request-image.png`.
- The gateway requires four 960×600 PNGs. The original native-resolution images
  were absent from this archive, so the test removed the prepared mosaic's right
  reflection padding, upscaled its 307×192 content to 1920×1200, and split it into
  four views. This tests gateway decoding/preprocessing and serving latency; it
  does not establish native-camera compression cost, prediction accuracy, or task
  success. The encoded gateway request was 1,467,536 bytes.
- Direct requests used `/v1/videos` with a 200 ms job-poll interval; the unmodified
  gateway also polls its internal vLLM job every 200 ms. Requests were sequential,
  with no model load/unload, container restart, robot connection or motor commands.
- The typed exploratory driver is `temp/MeasurePolicyLatency.fsx`; raw timings,
  fixture hashes and settings are preserved in the
  [benchmark data](benchmarks/policy-latency-2026-11-02.json).

The archive also contains an earlier two-warm-sample vLLM benchmark averaging
**0.905 s** reported inference and **1.034 s**
direct HTTP latency. That supports the earlier roughly one-second observation;
the table above records the actual timings from this new run.

## Historical gateway and direct vLLM access

The former app gateway was `policy/gateway.py`, a small Python HTTP adapter inside
`axol-policy-preview`. It listens on port 8011. The app sends four PNG images,
16 joint/gripper state values and a task to `/predict`; the adapter creates the
training-compatible camera mosaic and prompt, submits a vLLM policy job, polls
for completion, and validates/returns the native 32×16 action array.

Inside that container, the gateway reaches vLLM at `127.0.0.1:8000`. On the PC,
the same vLLM service is published at `127.0.0.1:8009`. The generic completion
model's separate PC port 8000 is a different service.

The gateway was an optional adapter and has now been removed. The direct HTTP
benchmark demonstrates that vLLM accepts the prepared policy request without it.
The replacement direct F# client preserves the exact image preprocessing, prompt,
measured-state conditioning, multipart job submission/polling and output checks.
Changing the configured URL alone would not work: `/predict` and `/v1/videos`
have different request/response contracts. The existing in-container Axol model
extension for native 16-channel policy conditioning would still be needed.

Direct warm HTTP mean was 1.470 s versus 1.505 s through the gateway in these
sequential runs. This does not isolate gateway overhead—the two paths were
measured separately and used differently prepared images—but it provides no
evidence that the gateway is a large steady-state latency bottleneck. Neither
serving path grants motor authority or replaces independent trajectory checks.

## What these timings mean

Use approximately **1.5 seconds warm gateway latency** as the current measured
serving baseline, rather than 4.5 seconds. A native 32-step chunk at 15 Hz spans
roughly two seconds; the executed trajectory can be longer after retiming.
End-to-end scheduling still needs measured camera capture, network, planning,
independent validation and observation-age budgets. Active completion-model
contention and varied live inputs require a separate benchmark.

The 500 ms remote movement-authority budget is maintained by independent
heartbeats; it is not the model-inference deadline. This benchmark changed no
robot safety checks, inference settings, services or application behavior.

## Updated F# direct-client measurement

After removing the gateway and packaging the sampler dependencies, the actual F#
`PolicyClient.predictWithCancellation` completed 21 archived replay requests. The
20 warm requests averaged **1.352 s**, with p50 **1.314 s**,
p95 **1.468 s**, and maximum **1.601 s**. The first observed
request in this batch took 1.523 s; a preceding single-request smoke test
took 2.147 s. All returned finite 32×16 native actions with preserved input state.

This path includes F# PNG decoding/preparation, the versioned model identity check,
HTTP transfer, 50 ms job polling and response validation. It excludes capture, SSH,
trajectory planning/acceptance and robot execution. The generic completion model
was stopped in this run, unlike the earlier resident-but-idle gateway measurement;
the results do not isolate the benefit of gateway removal. The recorded native
images were reconstructed from the archived prepared mosaic as documented above.
See [raw F# direct-client samples](benchmarks/policy-direct-fsharp-2026-11-02.json).
