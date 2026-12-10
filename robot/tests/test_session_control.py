import io
import json
import sys
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import session


class SessionControlTests(unittest.TestCase):
    def test_authenticated_start_requires_explicit_start(self):
        for value, expected in [("", False), ("AXOL_STOP\n", False), ("bad\n", False), ("AXOL_START\n", True)]:
            output = io.StringIO()
            self.assertEqual(expected, session.authorize_stdin(io.StringIO(value), output))
            self.assertEqual("SESSION_AUTHENTICATED\n", output.getvalue())

    def test_quic_camera_configuration_reaches_the_peer_bootstrap(self):
        nonce = "a" * 32
        values = dict(admissionMs=100, retentionMs=400, partialTimeoutMs=300, keepAliveMs=1000)
        def bootstrap(suffix):
            received = {}
            control = io.StringIO(f"AXOL_QUIC {nonce}{suffix}\nAXOL_START\n")
            self.assertTrue(session.authorize_stdin(control, io.StringIO(), livekit=received))
            return received
        self.assertEqual({"quic_session": nonce}, bootstrap(""))
        self.assertEqual(values, json.loads(bootstrap(" " + json.dumps(values))["camera_channel"]))
        negotiated = bootstrap(" " + json.dumps(dict(values, controllerPort=48071)))
        self.assertEqual(48071, negotiated["controller_port"])
        self.assertEqual(values, json.loads(negotiated["camera_channel"]))
        for port in (True, 0, 65536):
            with self.assertRaises(ValueError):
                bootstrap(" " + json.dumps(dict(values, controllerPort=port)))
        for invalid in (dict(values, keepAliveMs=0), dict(values, retentionMs=True), dict(values, unknown=2)):
            with self.assertRaises(ValueError):
                bootstrap(" " + json.dumps(invalid))

    def test_eof_or_stop_request_ends_session(self):
        for value in ["", "AXOL_STOP\n", "unexpected\n"]:
            stop = Mock()
            session.monitor_stdin(io.StringIO(value), stop)
            stop.assert_called_once_with()

    def test_cancel_before_start_never_claims_hardware(self):
        with patch.object(sys, "argv", ["session.py", "run", "--stdin-control"]), \
             patch.object(sys, "platform", "linux"), patch.object(session.os, "geteuid", return_value=0, create=True), \
             patch.object(sys, "stdin", io.StringIO("AXOL_STOP\n")), patch.object(sys, "stdout", io.StringIO()), \
             patch.object(session, "run_session") as run:
            session.main()
            run.assert_not_called()

    def test_explicit_start_enters_supervisor(self):
        with patch.object(sys, "argv", ["session.py", "run", "--stdin-control"]), \
             patch.object(sys, "platform", "linux"), patch.object(session.os, "geteuid", return_value=0, create=True), \
             patch.object(sys, "stdin", io.StringIO("AXOL_START\n")), patch.object(sys, "stdout", io.StringIO()), \
             patch.object(session, "run_session") as run:
            session.main()
            self.assertTrue(run.call_args.args[0].stdin_control)


if __name__ == "__main__":
    unittest.main()
