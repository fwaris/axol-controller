"""Recorded above-floor deadlock; independent acceptance, never motor access."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
from test_raised_ready import sdk_fixture, plan_sdk
from preparation_kinematics import transforms
from task_surface_retarget import check_task_path, check_reserve_entry
from tip_height import lows, check_path
from sequential_cycle import validate_bounds


class ReserveEntryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        cls.model, cls.bundle = sdk_fixture(cls.folder.name)
        cls.request = json.loads((Path(__file__).resolve().parents[2] /
            'tests/Axol.Motion.Tests/reserve-entry-task-request.json').read_text())
        cls.route = plan_sdk(cls.model, cls.bundle, copy.deepcopy(cls.request))

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def test_complete_short_route_establishes_reserve_and_keeps_jaws(self):
        route = self.route
        rows = np.asarray(route['path'])
        h = np.stack([values for _, values in lows(self.model, transforms(self.model, rows))], axis=-1)
        self.assertGreaterEqual(h[0].min(), .580)
        self.assertLess(h[0].min(), .585)
        self.assertGreaterEqual(h[-1].min(), .585)
        self.assertEqual(1, route['reserve_entry_version'])
        check_path(self.model, rows, .570)
        check_task_path(self.model, rows, .570, self.request['action'], route)
        validate_bounds(self.model, route)
        native = np.asarray(route['path16'])
        np.testing.assert_allclose(native[:, [7, 15]], np.tile(native[0, [7, 15]], (len(native), 1)))
        for key in ('velocity16', 'acceleration16'):
            np.testing.assert_allclose(route[key][-1], 0., atol=1e-10)

    def test_missing_mismatched_or_streaming_permission_rejects(self):
        for change in ({'reserve_entry_version': None}, {'reserve_entry_version': True},
                       {'reserve_entry_version': 2}, {'execution_strategy': 'streaming'},
                       {'splice': {'q': self.request['action']['state']}}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                check_task_path(self.model, self.route['path'], .570,
                                dict(self.request['action'], **change), self.route)
        changed = dict(self.route)
        changed.pop('reserve_entry_version')
        with self.assertRaises(ValueError):
            check_task_path(self.model, self.route['path'], .570, self.request['action'], changed)

    def test_floor_violation_early_stop_and_lowering_reject(self):
        rows = np.asarray(self.route['path'])
        for path, height in ((rows, .580), (rows[:2], .570),
                             (rows[[0, -1, 0, -1]], .570)):
            with self.subTest(height=height, count=len(path)), self.assertRaises(ValueError):
                check_reserve_entry(self.model, path, height)

    def test_interpolation_cannot_hide_a_surface_dip(self):
        start, end = np.asarray(self.route['path'])[[0, -1]]
        joint = int(np.argmax(np.abs(end-start)))
        def dip(model, q):
            frames = transforms(model, q)
            phase = (q[:, joint]-start[joint])/(end[joint]-start[joint])
            frames['left_gripper'][:, 2, 3] -= .02*np.sin(np.pi*phase)
            return frames
        with patch('task_surface_retarget.transforms', side_effect=dip), self.assertRaises(ValueError):
            check_reserve_entry(self.model, np.stack([start, end]), .570)
