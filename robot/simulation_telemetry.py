"""One-way, best-effort local visualization. Never supplies motor authority."""
from __future__ import annotations

import json
import math
import os
import socket
import uuid


class TelemetryPublisher:
    def __init__(self):
        port = os.environ.get("AXOL_SIMULATION_VIEWER_PORT")
        self.endpoint = ("127.0.0.1", int(port)) if port else None
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if port else None
        if self.socket is not None:
            self.socket.setblocking(False)
        self.generation = str(uuid.uuid4())
        self.sequence = 0

    def publish(self, joints):
        if self.socket is None:
            return
        self.sequence += 1
        packet = dict(version=1, simulation=True, generation=self.generation,
                      sequence=self.sequence, joints=joints.tolist())
        try:
            self.socket.sendto(json.dumps(packet, allow_nan=False).encode(), self.endpoint)
        except OSError:
            pass  # Visualization failure must not block or interrupt control.

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None


class LatestTelemetry:
    """Bounded viewer state: reject malformed, reordered and competing streams."""
    def __init__(self):
        self.generation = None
        self.sequence = 0
        self.received = float("-inf")
        self.joints = None

    def accept(self, raw, now):
        try:
            value = json.loads(raw)
            generation = str(uuid.UUID(value["generation"]))
            sequence = value["sequence"]
            joints = value["joints"]
            if (value.get("version") != 1 or value.get("simulation") is not True
                    or type(sequence) is not int or sequence <= 0
                    or not isinstance(joints, list) or len(joints) != 14
                    or any(type(x) not in (int, float) or not math.isfinite(x) for x in joints)):
                return False
            if generation == self.generation:
                if sequence <= self.sequence:
                    return False
            elif self.fresh(now):
                return False
            self.generation, self.sequence = generation, sequence
            self.received, self.joints = now, tuple(joints)
            return True
        except (ValueError, KeyError, TypeError, UnicodeError):
            return False

    def fresh(self, now):
        return 0 <= now - self.received < .5
