"""Host RAM diagnostics and release of unused allocator pages; never GPU state."""
import ctypes
import gc
from pathlib import Path


def _proc_values(path):
    try:
        return {parts[0].rstrip(":"): int(parts[1]) * 1024
                for line in Path(path).read_text().splitlines()
                if len(parts := line.split()) >= 3 and parts[2] == "kB"}
    except (OSError, ValueError):
        return {}


def snapshot():
    process, system = _proc_values("/proc/self/status"), _proc_values("/proc/meminfo")
    return {"host_rss_bytes": process.get("VmRSS"),
            "host_swap_bytes": process.get("VmSwap"),
            "host_available_bytes": system.get("MemAvailable")}


def release_unused():
    before = snapshot()
    gc.collect()
    try:
        trim = ctypes.CDLL(None).malloc_trim
        trim.argtypes, trim.restype = [ctypes.c_size_t], ctypes.c_int
        trim(0)
    except (AttributeError, OSError):
        pass  # Non-glibc hosts still get cyclic garbage collection.
    return {"before": before, "after": snapshot()}
