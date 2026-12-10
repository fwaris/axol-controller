import io
import json
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_model import Model
from jetson_pose import trajectory
from planning_worker import plan
from preparation_geometry import DEFAULT_DESTINATIONS, default_pose_target
from session import authorize_stdin

import numpy as np


class JetsonPoseTests(unittest.TestCase):
    limits = dict(elbow=.015, velocity=.05, acceleration=.05, tip=.01)

    def test_negotiation_is_explicit_and_has_no_desktop_credentials(self):
        config = json.dumps(dict(version=1, **self.limits))
        stream = io.StringIO("AXOL_QUIC " + "a"*32 + "\nAXOL_JETSON_PREVIEW " + config + "\nAXOL_START\n")
        received, out = {}, io.StringIO()
        self.assertTrue(authorize_stdin(stream, out, received, {}))
        self.assertEqual(received, dict(jetson_limits=self.limits))
        self.assertEqual("SESSION_AUTHENTICATED\n", out.getvalue())
        with self.assertRaises(ValueError):
            authorize_stdin(io.StringIO("AXOL_JETSON_PREVIEW " + config + "\nAXOL_START\n"), io.StringIO(), {}, {})

    def test_motion_requires_distinct_session_negotiation(self):
        config = json.dumps(dict(version=1, **self.limits))
        stream = io.StringIO("AXOL_QUIC " + "a"*32 + "\nAXOL_JETSON_MOTION " + config + "\nAXOL_START\n")
        received = {}
        self.assertTrue(authorize_stdin(stream, io.StringIO(), received, {}))
        self.assertEqual(received, dict(jetson_limits=self.limits, named_execution=True))

    def test_unsupported_goal_cannot_fall_back_to_workstation(self):
        with patch.dict(os.environ, AXOL_JETSON_PREVIEW=json.dumps(self.limits)), patch("planning_worker.plan_on_app") as remote:
            with self.assertRaisesRegex(ValueError, "workstation-cleared"):
                plan(dict(action=dict(kind="task_policy")), True)
            remote.assert_not_called()

    def test_table_ready_targets_clear_cosmos_floor_on_sdk_model(self):
        from tempfile import TemporaryDirectory
        from test_raised_ready import sdk_fixture
        from test_tip_height import binding
        from preparation_geometry import CARRY_POLICY, DEFAULT_POSE_POLICY
        from pose_scene_override import POLICY, source
        from tip_height import arm_surface_lows, check_rows
        with TemporaryDirectory() as folder, patch.dict(os.environ, AXOL_JETSON_PREVIEW=json.dumps(self.limits)):
            model, bundle = sdk_fixture(folder)
            for destination in ("table_ready", "table_ready_splayed"):
                profile = DEFAULT_DESTINATIONS[destination]
                start = default_pose_target(profile,model.id)
                with self.assertRaises(ValueError):
                    check_rows(model,[start],.570,surfaces=arm_surface_lows)
                command = source(dict(kind="task_operator_preview",destination=destination,
                                      pose_scene_override_policy=POLICY,**binding(.570)))
                action = dict(kind=profile, operator_direct=True,model_id=model.id,request_id="preview",
                              default_pose_policy=DEFAULT_POSE_POLICY,carry_policy=CARRY_POLICY,
                              preparation_binding=dict(carry_policy=CARRY_POLICY,default_pose_policy=DEFAULT_POSE_POLICY,location="unmodeled_scene"),
                              pose_scene_override_policy=POLICY,table_ready_goal_height=command["table_ready_goal_height"])
                with patch("app_motion_model.collision_context", return_value=(model,None,None,model.names)), \
                     patch("app_motion_model.model_bundle", return_value=bundle):
                    accepted = plan(dict(start=start.tolist(),action=action), True)
                self.assertEqual(.570,accepted["table_ready_goal_height"])
                check_rows(model,[accepted["target"]],.585,surfaces=arm_surface_lows)
                np.testing.assert_allclose(accepted["target"],accepted["path"][-1])
                from preparation_geometry import scene_default_pose_target
                with self.assertRaisesRegex(ValueError,"No Table Ready posture"):
                    scene_default_pose_target(profile,model,dict(action,table_ready_goal_height=1.5))

    def test_table_transfer_reverses_the_checked_waypoints(self):
        from tempfile import TemporaryDirectory
        from test_raised_ready import sdk_fixture
        from preparation_geometry import CARRY_POLICY, DEFAULT_POSE_POLICY
        from jetson_pose import named_pose, transfer_points

        with TemporaryDirectory() as folder:
            model, bundle = sdk_fixture(folder)
            vr = DEFAULT_DESTINATIONS["vr_ready"]
            start = default_pose_target(vr, model.id)
            for destination in ("table_ready", "vr_ready", "table_ready_splayed", "vr_ready"):
                profile = DEFAULT_DESTINATIONS[destination]
                goal = default_pose_target(profile, model.id)
                points = transfer_points(model, start, goal, profile)
                self.assertEqual(len(points), 4)
                if profile == vr:
                    np.testing.assert_array_equal(points, forward[::-1])
                else:
                    forward = points
                action = dict(kind=profile, model_id=model.id, request_id="table-transfer",
                              default_pose_policy=DEFAULT_POSE_POLICY, carry_policy=CARRY_POLICY,
                              preparation_binding=dict(location="at_table", carry_policy=CARRY_POLICY,
                                                       default_pose_policy=DEFAULT_POSE_POLICY),
                              workspace=dict(near=.32, far=1.5, left=1., right=-1., height=.57))
                with patch("app_motion_model.collision_context", return_value=(model, None, None, model.names)), patch(
                        "app_motion_model.model_bundle", return_value=bundle):
                    accepted = named_pose(dict(action=action, start=start.tolist()), True, self.limits)
                path = np.array(accepted["path"])
                for waypoint in points:
                    self.assertLess(np.min(np.max(np.abs(path - waypoint), axis=1)), 1e-8)
                start = goal

    def test_direct_clock_preserves_endpoints_and_elbow_limit(self):
        model = Model()
        goal = default_pose_target(DEFAULT_DESTINATIONS["vr_ready"], model.id)
        start = goal.copy()
        start[3] += .01
        path, ends = trajectory(model, start, goal, self.limits)
        np.testing.assert_array_equal(path[0], start)
        np.testing.assert_array_equal(path[-1], goal)
        self.assertEqual(ends, [(len(path)-1)/120])
        self.assertLessEqual(abs(np.diff(path[:,3])).max()*120, self.limits["elbow"])

    def test_shadow_snapshot_preserves_frame_identity_and_pixels(self):
        import base64
        import threading
        import time
        from PIL import Image
        from video_stream import NativeCapture
        capture = object.__new__(NativeCapture)
        capture.gate = threading.Lock()
        capture.spec = {"slot": "left_arm"}
        now = time.monotonic()
        header = dict(seen=now, latest_seen=now, exposure_times=[now], source_id="left-source")
        bgra = np.zeros((1, 600, 960, 4), dtype=np.uint8)
        bgra[..., 2] = 255
        capture.published_policy_frame = (43, "video-generation", header, bgra)
        try:
            snap = capture.policy_snapshot()
        except ModuleNotFoundError as error:
            if error.name != "cv2":
                raise
            self.skipTest("Native camera image encoder unavailable")
        self.assertEqual((43, "video-generation", now),
                         (snap["sequence"], snap["stream_generation"], snap["exposure_times"]["left_wrist"]))
        image = Image.open(io.BytesIO(base64.b64decode(snap["images"]["left_wrist"])))
        self.assertEqual((255, 0, 0), image.getpixel((0, 0)))
