import asyncio
from dataclasses import replace
import math
from pathlib import Path
import stat
import sys
import types
import unittest
from unittest.mock import AsyncMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from wrist_reference import (POLICY, SDK_VERSION, RESOLVER_SHA256, OFFSETS, Reference, Sample,
                             read_reference, validate_reference, validate_samples, _restore)

RAW = tuple(map(math.radians, (-41.254972087793895, -105.88594028043312, 11.90110320625361, 166.3640900907249)))
EXPECTED = tuple(map(math.radians, (48.74503154019751, -15.864084234216756, -78.18632973110569, 76.47337292877985)))
IDENTITY = dict(sdk_version=SDK_VERSION, resolver_sha256=RESOLVER_SHA256, hub_serial="test-hub", boot_id="test-boot")


def record():
    return dict(version=1, policy=POLICY, confirmed_no_motor_changes=True, **IDENTITY,
                model_id="test-geometry", created=99., expires=200., captured=90.,
                observation_id="5269aac9-81a3-4fa7-aff9-31a63d0fd642", source_sha256="a" * 64,
                expected_wrist_joints=list(EXPECTED))


def samples():
    return tuple(Sample(100. + i * .06, 100.005 + i * .06, RAW, (True,) * 4) for i in range(3))


class ValidationTests(unittest.TestCase):
    def test_recorded_four_wrist_comparison_and_wrap_alternative(self):
        reference = validate_reference(record(), IDENTITY, "test-geometry", 100.13)
        self.assertEqual(-math.pi / 2, validate_samples(reference, samples(), 100.13))
        self.assertAlmostEqual(76.3640900907249, math.degrees(RAW[-1] - math.pi / 2))
        self.assertAlmostEqual(-103.6359099092751, math.degrees(RAW[-1] - 2 * math.pi + math.pi / 2))
        self.assertLess(max(abs(raw + off - old) for raw, off, old in zip(RAW, OFFSETS, EXPECTED)), math.radians(.12))

    def test_changed_binding_expiry_missing_confirmation_and_invalid_values_reject(self):
        changes = [{key: "different"} for key in IDENTITY]
        changes += [dict(version=2), dict(version=True), dict(policy="different"), dict(confirmed_no_motor_changes=False),
                    dict(model_id="different"), dict(created=101.), dict(expires=100.),
                    dict(expires=30000.), dict(captured=102.), dict(source_sha256=""),
                    dict(observation_id="broken"), dict(expected_wrist_joints=[0.] * 3),
                    dict(expected_wrist_joints=[float("nan")] * 4), dict(expected_wrist_joints=[True] * 4)]
        for values in changes:
            with self.subTest(values=values), self.assertRaises((ValueError, TypeError)):
                validate_reference(dict(record(), **values), IDENTITY, "test-geometry", 100.)
        for key in ("sdk_version", "resolver_sha256"):
            identity = dict(IDENTITY, **{key: "new"})
            with self.assertRaises(ValueError):
                validate_reference(dict(record(), **{key: "new"}), identity, "test-geometry", 100.)

    def test_wrong_stop_fault_motion_scale_free_positions_and_stale_samples_reject(self):
        reference = Reference("test", EXPECTED)
        frames = samples()
        cases = [frames[:2], (replace(frames[0], healthy=(True, True, True, False)), *frames[1:]),
                 (replace(frames[0], raw=(float("nan"), *RAW[1:])), *frames[1:]),
                 (replace(frames[0], began=99.), *frames[1:]),
                 (frames[0], frames[0], frames[2]),
                 (replace(frames[0], raw=(*RAW[:3], RAW[3] + math.radians(.11))), *frames[1:]),
                 tuple(replace(f, raw=(*RAW[:3], RAW[3] - 2 * math.pi)) for f in frames)]
        for rows in cases:
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                validate_samples(reference, rows, 100.13)
        with self.assertRaises(ValueError):
            validate_samples(reference, frames, 101.)
        for i in range(4):
            expected = list(EXPECTED); expected[i] += math.radians(.5)
            with self.assertRaises(ValueError):
                validate_samples(Reference("test", tuple(expected)), frames, 100.13)

    def test_reference_loader_rejects_public_nonroot_and_symlink_files(self):
        import tempfile
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "ref.json"
            path.write_text("{}")
            for info in (types.SimpleNamespace(st_mode=stat.S_IFREG | 0o644, st_uid=0, st_size=2, st_nlink=1),
                         types.SimpleNamespace(st_mode=stat.S_IFREG | 0o600, st_uid=1000, st_size=2, st_nlink=1),
                         types.SimpleNamespace(st_mode=stat.S_IFREG | 0o600, st_uid=0, st_size=9000, st_nlink=1),
                         types.SimpleNamespace(st_mode=stat.S_IFLNK | 0o600, st_uid=0, st_size=2, st_nlink=1)):
                with patch("wrist_reference.os.fstat", return_value=info), self.assertRaises(ValueError):
                    read_reference(path)
            private = types.SimpleNamespace(st_mode=stat.S_IFREG | 0o600, st_uid=0, st_size=2, st_nlink=1)
            with patch("wrist_reference.os.fstat", return_value=private):
                self.assertEqual({}, read_reference(path))


class FakeMotorError(Exception):
    pass


class FakeClock:
    def __init__(self): self.value = 100.
    def __call__(self): return self.value
    async def sleep(self, seconds): self.value += seconds


class FakeDriver:
    MOTOR_TYPE = "damiao"
    def __init__(self, motor_id):
        self._motor_id = motor_id
        self._feedback_id = motor_id + 16
        self._p_max = 12.5
        self.last_status = "healthy"
        self._read_limits = AsyncMock()


class FakeMotor:
    def __init__(self, raw, motor_id):
        self._driver = FakeDriver(motor_id)
        self.get_position = AsyncMock(return_value=raw)


class FakeArm:
    def __init__(self, side, ambiguity=True):
        self.motors = {j: FakeMotor(RAW[side * 2 + i], j + 1) for i, j in enumerate((5, 6))}
        self._joint_offsets = [0.] * 8
        self._unresolved_offsets = {6} if side == 1 and ambiguity else set()
        if self._unresolved_offsets: self._joint_offsets[6] = math.nan
        self.calls = []
    async def resolve_joint_offsets(self, joints=None):
        self.calls.append(joints)
        if joints == {6} and self._unresolved_offsets: raise FakeMotorError("native ambiguity")


class RecoveryTests(unittest.IsolatedAsyncioTestCase):
    def setup_backend(self, ambiguity=True):
        left, right = FakeArm(0, ambiguity), FakeArm(1, ambiguity)
        ql, qr = [0.] * 8, [0.] * 8
        ql[5:7] = [RAW[0] + OFFSETS[0], RAW[1] + OFFSETS[1]]
        qr[5:7] = [RAW[2] + OFFSETS[2], RAW[3] + OFFSETS[3]]
        robot = types.SimpleNamespace(left=left, right=right, _armed=False,
                                      get_positions=AsyncMock(return_value=(ql, qr)))
        def validate(q):
            if q.shape != (14,): raise ValueError("invalid joint vector")
        model = types.SimpleNamespace(id="test-geometry", validate_measured=validate)
        return robot, model

    async def run_recovery(self, robot, model, load=None, identity=None, **kwargs):
        clock = FakeClock()
        def resolver(joint, raw): raise FakeMotorError("native ambiguity")
        return await _restore(robot, model, 5, 6, set(range(7)), FakeMotorError, "healthy", resolver,
                              load or record, lambda: IDENTITY if identity is None else identity,
                              clock, clock.sleep, **kwargs)

    async def test_restore_reads_only_exact_reference_and_all_other_native_gates(self):
        robot, model = self.setup_backend()
        result = await self.run_recovery(robot, model)
        self.assertEqual(0, result["motor_writes"])
        self.assertAlmostEqual(76.3640900907249, result["joint_degrees"])
        self.assertEqual(-math.pi / 2, robot.right._joint_offsets[6])
        self.assertEqual(set(), robot.right._unresolved_offsets)
        self.assertEqual([set(range(6)), {6}], robot.right.calls)
        self.assertEqual([None], robot.left.calls)
        self.assertFalse(robot._armed)
        for arm in (robot.left, robot.right):
            for motor in arm.motors.values():
                self.assertEqual(3, motor.get_position.await_count)
                motor._driver._read_limits.assert_awaited_once()
        robot.get_positions.assert_awaited_once()

    async def test_normal_resolution_ignores_even_unusable_reference(self):
        robot, model = self.setup_backend(False)
        def load(): raise AssertionError("Normal SDK must not use a reference")
        self.assertIsNone(await self.run_recovery(robot, model, load))
        robot.get_positions.assert_not_awaited()

    async def test_sdk_upgrade_reports_native_failure_and_does_not_reuse_the_reference(self):
        robot, model = self.setup_backend()
        upgraded = dict(IDENTITY, sdk_version="0.2.48")
        with self.assertRaisesRegex(
            ValueError, r"sdk_version \(recorded '0\.2\.43', installed '0\.2\.48'\).*native ambiguity"
        ):
            await self.run_recovery(robot, model, identity=upgraded)
        self.assertTrue(math.isnan(robot.right._joint_offsets[6]))
        self.assertEqual({6}, robot.right._unresolved_offsets)
        robot.right.motors[6].get_position.assert_not_awaited()

    async def test_fault_wrong_driver_scale_identity_and_changed_posture_never_restore(self):
        for error in ("fault", "driver", "motor_id", "feedback_id", "scale", "armed", "posture", "identity", "missing"):
            robot, model = self.setup_backend()
            motor = robot.right.motors[6]
            load = record
            if error == "fault": motor._driver.last_status = "fault"
            if error == "driver": motor._driver.MOTOR_TYPE = "other"
            if error == "motor_id": motor._driver._motor_id = 8
            if error == "feedback_id": motor._driver._feedback_id = 30
            if error == "scale": motor._driver._p_max = 25.
            if error == "armed": robot._armed = True
            if error == "posture": motor.get_position.return_value = RAW[-1] - .1
            if error == "identity": load = lambda: dict(record(), hub_serial="other")
            if error == "missing":
                def load(): raise FileNotFoundError("no approved reference")
            with self.subTest(error=error), self.assertRaises((ValueError, FileNotFoundError)):
                await self.run_recovery(robot, model, load)
            self.assertTrue(math.isnan(robot.right._joint_offsets[6]))
            self.assertEqual({6}, robot.right._unresolved_offsets)
            robot.get_positions.assert_not_awaited()

    async def test_native_failure_on_another_joint_cannot_use_reference(self):
        robot, model = self.setup_backend()
        robot.left.resolve_joint_offsets = AsyncMock(side_effect=FakeMotorError("left invalid"))
        with self.assertRaisesRegex(FakeMotorError, "left invalid"):
            await self.run_recovery(robot, model)
        self.assertTrue(math.isnan(robot.right._joint_offsets[6]))

    async def test_validation_failure_and_cancellation_restore_unresolved_state(self):
        for error in (ValueError("invalid measured joints"), asyncio.CancelledError()):
            robot, model = self.setup_backend()
            robot.get_positions.side_effect = error
            with self.subTest(error=type(error).__name__), self.assertRaises(type(error)):
                await self.run_recovery(robot, model)
            self.assertTrue(math.isnan(robot.right._joint_offsets[6]))
            self.assertEqual({6}, robot.right._unresolved_offsets)

    async def test_changed_final_measurement_rolls_back(self):
        robot, model = self.setup_backend()
        robot.get_positions.return_value[1][6] += math.radians(.11)
        with self.assertRaisesRegex(ValueError, "changed"):
            await self.run_recovery(robot, model)
        self.assertTrue(math.isnan(robot.right._joint_offsets[6]))


if __name__ == "__main__": unittest.main()
