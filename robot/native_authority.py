"""Motor-side client of the Jetson Rust authority process. No local grant timer."""
import json
import socket
import subprocess
from pathlib import Path


class NativeRemoteAuthority:
    required = True

    def __init__(self, token, timeout_ms):
        self.timeout_ms = timeout_ms
        self.socket, child = socket.socketpair()
        try:
            self.process = subprocess.Popen([str(Path(__file__).with_name("axol-jetson")), "--authority"],
                                            stdin=child, stdout=child)
        finally:
            child.close()
        self.reader = self.socket.makefile("rb")
        self.failed = False
        self.socket.settimeout(2)
        try:
            if self.rpc(dict(token=token, budget_ms=timeout_ms, protocol_version=2)) != 2:
                raise ValueError("Incompatible Rust motion guard; redeploy controller bundle")
        except Exception:
            self.close()
            raise
        self.socket.settimeout(.04)

    def rpc(self, command):
        if self.failed:
            raise OSError("Rust movement authority service unavailable")
        payload = json.dumps(command, allow_nan=False).encode() + b"\n"
        if len(payload) > 8192:
            raise ValueError("Oversized Rust authority request")
        try:
            self.socket.sendall(payload)
            data = self.reader.readline(8193)
            if len(data) > 8192 or not data.endswith(b"\n"):
                raise OSError("Rust movement authority service disconnected")
            reply = json.loads(data)
        except (OSError, ValueError):
            self.failed = True
            raise
        if not reply["ok"]:
            raise ValueError(reply["error"])
        return reply.get("value")

    def snapshot(self):
        try:
            return self.rpc(dict(op="state"))
        except (OSError, ValueError):
            return dict(expired=True, connected=False, active=False, trace=None, last_accept=None,
                        reason="Rust movement authority service unavailable; hold retained")

    @property
    def connected(self):
        return self.snapshot()["connected"]

    @connected.setter
    def connected(self, value):
        if value:
            raise ValueError("Only the authenticated Rust receiver may open this channel")
        if not self.failed:
            try:
                self.owner(None)
            except (OSError, ValueError):
                self.failed = True

    def owner(self, generation):
        self.rpc(dict(op="owner", generation=generation))

    @property
    def last_received(self):
        state = self.snapshot()
        trace = dict(state["trace"] or {})
        if state["last_accept"] is not None:
            import time
            trace["last_renewal_age_ms"] = (time.monotonic() - state["last_accept"]) * 1000
        return trace

    def expired(self, last_authority):
        return self.snapshot()["expired"]

    def failure_reason(self):
        return self.snapshot()["reason"] or f"Remote movement authority expired; {self.timeout_ms} ms budget"

    def begin(self, message):
        self.rpc(dict(op="begin", message={key: message.get(key) for key in
                 ("epoch","authority_id","authority_epoch","authority_deadline","can_move","age_ms")}))

    def control_renewal(self, message, generation, epoch):
        try:
            return self.rpc(dict(op="control_renewal", sequence=message.get("sequence"), kind=message.get("kind"), generation=message.get("generation"),
                                 epoch=message.get("epoch"), current_epoch=epoch, message=message["lease_renewal"]))
        except (OSError, ValueError):
            return "invalid"

    def tracking(self, measured, target, limit_deg, jaws=None):
        sample = dict(measured=list(measured), target=list(target), limit_deg=limit_deg,
                      jaws=[list(values) for values in jaws] if jaws is not None else None)
        return self.rpc(dict(op="tracking", sample=sample))

    def motion_tick(self, gap, feedback_age, elapsed, native_reset, last_authority):
        try:
            reply = self.rpc(dict(op="motion_tick", tick=dict(gap=gap, feedback_age=feedback_age,
                                  elapsed=elapsed, native_reset=native_reset)))
            return reply["pause"], reply["expiry"]
        except (OSError, ValueError):
            return "Rust movement authority service unavailable; hold retained", {}

    def revoke(self, reason=None):
        try:
            self.rpc(dict(op="stop", reason=reason))
        except (OSError, ValueError):
            pass  # Continue into the SDK hold even when the worker is gone.

    def close(self):
        self.socket.close()
        self.reader.close()
        if self.process.poll() is None:
            self.process.terminate()
        self.process.wait(timeout=2)
