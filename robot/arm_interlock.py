"""Session-local wheel/arm exclusion. Atomic status files never grant motion."""
from __future__ import annotations

import json
import os
import time
from pathlib import Path


def open_base_snapshot(path):
    """Keep an immutable opened generation readable across atomic replacement."""
    if os.name != "nt":
        return path.open("r", encoding="utf-8")
    # CRT open() omits FILE_SHARE_DELETE. On Windows that can conflict with
    # the publisher's atomic replace. Share replacement, never partial writes.
    import ctypes
    from ctypes import wintypes
    import msvcrt
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    create = kernel.CreateFileW
    create.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
                      wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
    create.restype = wintypes.HANDLE
    close = kernel.CloseHandle
    close.argtypes = [wintypes.HANDLE]
    close.restype = wintypes.BOOL
    deadline = time.monotonic() + .005
    while True:
        handle = create(str(path), 0x80000000, 0x1 | 0x2 | 0x4, None, 3, 0x80, None)
        if handle != ctypes.c_void_p(-1).value:
            break
        error = ctypes.get_last_error()
        if error not in (2, 32, 303) or time.monotonic() >= deadline:
            raise ctypes.WinError(error)
        # Rename may briefly hide the pathname. Never use a cached snapshot or
        # renew its timestamp; stationary_error checks age after this bounded wait.
        time.sleep(.0005)
    try:
        descriptor = msvcrt.open_osfhandle(handle, os.O_RDONLY)
    except BaseException:
        close(handle)
        raise
    return os.fdopen(descriptor, "r", encoding="utf-8")


def replace_base_snapshot(temporary, destination):
    if os.name != "nt":
        temporary.replace(destination)
        return
    import ctypes
    from ctypes import wintypes
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    create = kernel.CreateFileW
    create.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
                      wintypes.LPVOID, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
    create.restype = wintypes.HANDLE
    close = kernel.CloseHandle
    close.argtypes = [wintypes.HANDLE]
    close.restype = wintypes.BOOL
    rename = kernel.SetFileInformationByHandle
    rename.argtypes = [wintypes.HANDLE, ctypes.c_int, wintypes.LPVOID, wintypes.DWORD]
    rename.restype = wintypes.BOOL
    name = os.path.abspath(destination).encode("utf-16-le")

    class RenameInfo(ctypes.Structure):
        _fields_ = [("Flags", wintypes.DWORD), ("RootDirectory", wintypes.HANDLE),
                    ("FileNameLength", wintypes.DWORD), ("FileName", ctypes.c_byte * (len(name) + 2))]

    info = RenameInfo()
    info.Flags = 0x1 | 0x2  # REPLACE_IF_EXISTS | POSIX_SEMANTICS
    info.FileNameLength = len(name)
    ctypes.memmove(ctypes.addressof(info) + RenameInfo.FileName.offset, name, len(name))
    # Keep the source shared throughout publication. Old readers retain their
    # generation; new readers can open the replacement before this handle closes.
    handle = create(str(temporary), 0x10000, 0x1 | 0x2 | 0x4, None, 3, 0x80, None)
    if handle == ctypes.c_void_p(-1).value:
        raise ctypes.WinError(ctypes.get_last_error())
    try:
        if not rename(handle, 22, ctypes.byref(info), ctypes.sizeof(info)):  # FileRenameInfoEx
            raise ctypes.WinError(ctypes.get_last_error())
    finally:
        close(handle)




class Interlock:
    def __init__(self, prefix=None, clock=time.monotonic):
        prefix = prefix or os.environ.get("AXOL_CONTROLLER_INTERLOCK")
        self.prefix = Path(prefix) if prefix else None
        self.clock = clock

    @property
    def locked(self):
        return self.prefix is not None and self.prefix.with_suffix(".arms").exists()

    def enter(self):
        if self.prefix is None:
            raise RuntimeError("A supervised base interlock is required")
        self.prefix.with_suffix(".arms").write_text("Arm mode: wheel motion prohibited\n")

    def leave(self):
        if self.prefix is not None:
            self.prefix.with_suffix(".arms").unlink(missing_ok=True)

    def publish_base(self, status):
        if self.prefix is not None:
            temporary = self.prefix.with_suffix(".base.new")
            temporary.write_text(json.dumps(dict(status, seen=self.clock()), allow_nan=False))
            try:
                replace_base_snapshot(temporary, self.prefix.with_suffix(".base"))
            except PermissionError:
                # Windows simulation readers can briefly prevent replacement.
                # Retain the previous timestamp; stale base status denies arms.
                pass

    def publish_snapshot(self, suffix, state):
        if self.prefix is None:
            return
        destination = self.prefix.with_suffix(suffix)
        temporary = self.prefix.with_suffix(suffix + '.new')
        temporary.write_text(json.dumps(state, allow_nan=False))
        try:
            replace_base_snapshot(temporary, destination)
        except OSError:
            pass  # Do not refresh an unpublished timestamp.

    def read_snapshot(self, suffix):
        if self.prefix is None:
            raise ValueError('Navigation interlock is not configured')
        with open_base_snapshot(self.prefix.with_suffix(suffix)) as stream:
            return json.load(stream)

    def navigation_error(self, binding=None, observation=None):
        try:
            state = self.read_snapshot('.navigation')
            now = self.clock()
            if not self.locked or state.get('phase') != 'navigation' or not state.get('enabled'):
                return 'Navigation hold is not active'
            if not 0 <= now-state['seen'] <= .100:
                return 'Navigation arm telemetry is stale'
            if state.get('fault') or not 0 <= state['error_rad'] <= 2 * 3.141592653589793 / 180:
                return 'Navigation arm fault or tracking error exceeds 2 degrees'
            if binding and any(state.get(k) != binding.get(k) for k in ('arm_generation', 'pose_id')):
                return 'Navigation pose/session mismatch'
            camera = self.read_snapshot('.camera-left_arm')
            if not camera.get('live') or not 0 <= now-camera['seen'] <= .500:
                return 'Left wrist capture is unavailable or stale'
            if binding and camera.get('source_id') != binding.get('camera_source'):
                return 'Navigation camera generation changed'
            if observation is not None:
                captured = next((s['seen'] for s in camera['history'] if s['sequence'] == observation), None)
                if captured is None or not 0 <= now-captured <= 5:
                    return 'Reviewed observation expired; acquire a new image'
            return None
        except (OSError, KeyError, ValueError, TypeError) as error:
            return f'Navigation health unavailable: {type(error).__name__}: {error}'

    def positioning_error(self, binding):
        try:
            state = self.read_snapshot(".positioning")
            if not self.locked or state.get("phase") != "positioning" or not state.get("enabled"):
                return "Positioning hold is not active"
            if not 0 <= self.clock()-state["seen"] <= .100 or not 0 <= self.clock()-state["feedback_seen"] <= .100:
                return "Positioning arm feedback is stale"
            if state.get("fault") or not 0 <= state["error_rad"] <= 2*3.141592653589793/180:
                return "Positioning arm fault or tracking error above 2 degrees"
            if state.get("carry_policy") != "forward_fold_v1" or binding.get("carry_policy") != "forward_fold_v1":
                return "Forward-fold positioning policy required"
            if any(state.get(key) != binding.get(key) for key in ("token","arm_generation","arm_epoch","model_id","pose_digest","plan_id","carry_policy")):
                return "Positioning session/pose binding expired"
            return None
        except (OSError,KeyError,ValueError,TypeError):
            return "Positioning health unavailable"

    def operator_hold_error(self,binding,phase='held'):
        try:
            state=self.read_snapshot('.operator_hold')
            if not self.locked or state.get('phase')!=phase or not state.get('enabled'):return 'Operator arm hold is not active'
            if not 0<=self.clock()-state['seen']<=.100 or not 0<=self.clock()-state['feedback_seen']<=.100:return 'Operator arm hold feedback is stale'
            if state.get('fault') or not 0<=state['error_rad']<=2*3.141592653589793/180:return 'Operator arm hold fault or tracking error'
            if any(state.get(key)!=binding.get(key) for key in ('token','arm_generation','arm_epoch','model_id','pose_digest')):return 'Operator hold binding expired'
            return None
        except (OSError,KeyError,ValueError,TypeError):return 'Operator arm hold unavailable'

    def stationary(self):
        return self.stationary_error() is None

    def stationary_error(self):
        """Inspect one base snapshot; never grant authority from stale data."""
        if self.prefix is None:
            return "Base interlock is not configured"
        try:
            with open_base_snapshot(self.prefix.with_suffix(".base")) as snapshot:
                state = json.load(snapshot)
            age = self.clock() - state["seen"]
            if not 0 <= age < .150:
                return f"Base status age {age*1000:.1f} ms; required 0 <= age < 150 ms"
            if any(state.get("lift",{}).get(k) for k in ("moving","settling","token")):
                return "Center lift is adjusting; finish adjustment first"
            if state["armed"]:
                return "Base is armed"
            if state["fault"]:
                return f"Base fault: {state['fault']}"
            if not all(value == 0 for value in state["requested"].values()):
                return "Base has a nonzero requested motion"
            if state["enabled"] and not state["parked"]:
                return "Base wheels are enabled without parking hold"
            return None
        except (OSError, KeyError, ValueError, TypeError) as error:
            return f"Base status unavailable: {type(error).__name__}: {error}"
