import json
import os
from pathlib import Path
import socket
import sys
import unittest
import uuid
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation_telemetry import LatestTelemetry, TelemetryPublisher


class SimulationTelemetryTests(unittest.TestCase):
    def packet(self, generation, sequence=1, **changes):
        return json.dumps(dict(version=1, simulation=True, generation=generation,
                               sequence=sequence, joints=[0.]*14, **changes)).encode()

    def test_latest_rejects_reorder_competitors_and_marks_disconnect_stale(self):
        state = LatestTelemetry()
        first, second = str(uuid.uuid4()), str(uuid.uuid4())
        self.assertTrue(state.accept(self.packet(first), 10.))
        self.assertFalse(state.accept(self.packet(first), 10.1))
        self.assertFalse(state.accept(self.packet(second), 10.1))
        self.assertEqual(10., state.received)
        self.assertFalse(state.fresh(10.5))
        self.assertTrue(state.accept(self.packet(second), 10.5))
        self.assertTrue(state.accept(self.packet(second, 2), 10.6))
        self.assertEqual(2, state.sequence)

    def test_invalid_packets_do_not_change_retained_pose_or_freshness(self):
        state = LatestTelemetry()
        good = json.loads(self.packet(str(uuid.uuid4())))
        self.assertTrue(state.accept(json.dumps(good), 10.))
        for change in ({"joints": [0.]*13}, {"joints": [float("nan")]*14},
                       {"sequence": True}, {"simulation": False}, {"generation": "bad"}):
            self.assertFalse(state.accept(json.dumps(dict(good, **change)), 10.1))
        self.assertFalse(state.accept(b"{}", 10.1))
        self.assertFalse(state.accept(b"invalid", 10.1))
        self.assertEqual(10., state.received)
        self.assertEqual(tuple([0.]*14), state.joints)

    def test_publisher_is_one_way_loopback_and_failure_is_best_effort(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(1.)
            with patch.dict(os.environ, AXOL_SIMULATION_VIEWER_PORT=str(receiver.getsockname()[1])):
                publisher = TelemetryPublisher()
            try:
                q = np.arange(14, dtype=float)/10
                publisher.publish(q)
                raw, peer = receiver.recvfrom(4096)
                state = LatestTelemetry()
                self.assertEqual("127.0.0.1", peer[0])
                self.assertTrue(state.accept(raw, 10.))
                self.assertEqual(tuple(q), state.joints)
                with patch.object(publisher, "socket") as transport:
                    transport.sendto.side_effect = BlockingIOError()
                    publisher.publish(q)
            finally:
                publisher.close()

    def test_without_config_no_visualization_socket_is_opened(self):
        with patch.dict(os.environ, {}, clear=True):
            publisher = TelemetryPublisher()
        self.assertIsNone(publisher.socket)
        publisher.publish(np.zeros(14))
        publisher.close()
