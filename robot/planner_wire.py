"""Bounded local worker transport for independently validated servo samples."""
import asyncio
import json
import time
import numpy as np

DATASETS = (("path", 14), ("path16", 16), ("velocity16", 16), ("acceleration16", 16))
MAX_ROWS = 2881  # Existing 24-second task window at 120 Hz.
MAX_HEADER = 512 * 1024
MAX_BINARY = MAX_ROWS * sum(width for _, width in DATASETS) * 8


def uses_sample_arrays(response):
    plan = response.get("plan", {})
    return plan.get("continuity_version") == 1 or (
        plan.get("task") is True and response.get("timings", {}).get("desktop_submission") is True)


def encode_response(response):
    plan = response.get("plan", {})
    if not uses_sample_arrays(response):
        return json.dumps(response, allow_nan=False).encode() + b"\n", ()
    arrays, fields = [], []
    for name, width in DATASETS:
        values = np.asarray(plan[name], dtype="<f8", order="C")
        if values.ndim != 2 or values.shape[1] != width or not 2 <= len(values) <= MAX_ROWS or not np.isfinite(values).all():
            raise ValueError("Invalid validated task sample array")
        arrays.append(values.tobytes())
        fields.append(dict(name=name, rows=len(values), columns=width))
    header = dict(response, plan={key: value for key, value in plan.items() if key not in dict(DATASETS)},
                  sample_arrays=dict(version=1, datasets=fields))
    raw = json.dumps(header, allow_nan=False, separators=(",", ":")).encode() + b"\n"
    if len(raw) > MAX_HEADER:
        raise ValueError("Task metadata exceeds bound")
    return raw, tuple(arrays)


async def read_response(reader, maximum):
    raw = await asyncio.wait_for(reader.readline(), 300)
    if not raw.endswith(b"\n") or len(raw) > maximum:
        raise ValueError("Planner result exceeded bounds or worker exited")
    began = time.perf_counter()
    response = json.loads(raw)
    decoded = time.perf_counter() - began
    transfer = response.pop("sample_arrays", None)
    if transfer is None:
        return response
    if len(raw) > MAX_HEADER or transfer.get("version") != 1 or len(transfer.get("datasets", [])) != len(DATASETS):
        raise ValueError("Invalid task sample transfer")
    descriptors = transfer["datasets"]
    sizes = []
    for item, (name, width) in zip(descriptors, DATASETS):
        rows = item.get("rows")
        if item.get("name") != name or item.get("columns") != width or type(rows) is not int or not 2 <= rows <= MAX_ROWS:
            raise ValueError("Invalid task sample dimensions")
        sizes.append(rows * width * 8)
    if len({item["rows"] for item in descriptors}) != 1 or sum(sizes) > MAX_BINARY:
        raise ValueError("Inconsistent task sample lengths")
    if not uses_sample_arrays(response):
        raise ValueError("Task sample arrays require a continuous or desktop-submitted trajectory")
    payload = await asyncio.wait_for(reader.readexactly(sum(sizes)), 3)
    began = time.perf_counter()
    offset = 0
    for item, size in zip(descriptors, sizes):
        values = np.frombuffer(payload, dtype="<f8", count=size // 8, offset=offset).reshape(item["rows"], item["columns"])
        if not np.isfinite(values).all():
            raise ValueError("Non-finite task samples")
        response["plan"][item["name"]] = values
        offset += size
    response['wire_decode_seconds'] = decoded + time.perf_counter() - began
    return response
