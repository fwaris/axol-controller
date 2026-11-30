"""Python SDK boundary for the shared Rust policy gate."""
import ctypes
import hashlib
import json
import os
from pathlib import Path
import weakref


class PolicyGate:
    def __init__(self):
        library = "axol_policy_guard.dll" if os.name == "nt" else "libaxol_policy_guard.so"
        path = Path(os.environ.get("AXOL_QUIC_GUARD", Path(__file__).resolve().parent/"quic"/library))
        self.api = ctypes.CDLL(str(path))
        self.api.axol_gate_new.restype = ctypes.c_void_p
        self.api.axol_gate_free.argtypes = [ctypes.c_void_p]
        self.api.axol_gate_free.restype = None
        self.api.axol_gate_clear.argtypes = [ctypes.c_void_p]
        self.api.axol_gate_clear.restype = None
        self.api.axol_gate_offer.argtypes = [ctypes.c_void_p,ctypes.c_char_p,ctypes.c_uint64,ctypes.c_uint64]
        self.api.axol_gate_consume.argtypes = [ctypes.c_void_p,ctypes.c_char_p,ctypes.c_uint64]
        self.api.axol_gate_offer.restype = self.api.axol_gate_consume.restype = ctypes.c_bool
        self.handle = self.api.axol_gate_new()
        self.cleanup = weakref.finalize(self,self.api.axol_gate_free,self.handle)

    def clear(self):
        self.api.axol_gate_clear(self.handle)

    def offer(self, context, now, deadline):
        digest = hashlib.sha256(json.dumps(context,sort_keys=True,allow_nan=False,separators=(",",":")).encode()).digest()
        if not self.api.axol_gate_offer(self.handle,digest,int(now*1e6),int(deadline*1e6)):
            raise ValueError("QUIC planning observation expired")
        return digest

    def consume(self,digest,now):
        if not self.api.axol_gate_consume(self.handle,digest,int(now*1e6)):
            raise ValueError("QUIC observation expired, superseded, or already used")
