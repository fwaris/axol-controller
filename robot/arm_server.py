"""Loopback-only, supervised arm service. Connect reads; explicit enable holds.

Heavy IK runs in a process which imports no motor drivers. Only this process
streams measured/validated targets to the installed Axol controller.
"""
from __future__ import annotations

import argparse
import asyncio
from dataclasses import dataclass, replace
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
import uuid

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import numpy as np
from arm_authority import RemoteAuthority, clock_lower_bound
from arm_interlock import Interlock
from native_actions import native, ARM_SLOTS, GRIP_SLOTS
from task_executor import TaskExecutor
from tip_height import arm_surface_lows, task_surface_lows, lows, height_floor, bind_height, check_rows, require_binding, lowest_arm_parts
from arm_model import Model, RATE, vector, MEASURED_LIMIT_TOLERANCE
from sdk_reset import reset_profile, validate_reset_config


class SimulatedArms:
    simulation = True
    def __init__(self):
        self.model = Model()
        self.q = np.array([-.2, -.4, 0, .7, 0, -.3, 0, .2, .4, 0, -.7, 0, .3, 0], dtype=float)
        self.enabled = False
        self.policy_enabled = False
        self.grippers = np.ones(2)
        self.gripper_target = np.ones(2)
        self.viewer = None

    async def open(self):
        from simulation_telemetry import TelemetryPublisher
        self.viewer = TelemetryPublisher()

    async def enable(self):
        self.enabled = True

    async def enable_policy(self):
        self.enabled = True
        self.policy_enabled = True

    async def read(self):
        if self.viewer is not None:
            self.viewer.publish(self.q)
        return self.q.copy(), 0.0

    def begin_rest_guard(self, threshold):
        pass

    def rest_contact(self):
        return None

    async def command(self, q):
        self.model.validate_measured(q)
        self.q = q.copy()
        if self.policy_enabled:
            self.grippers = self.gripper_target.copy()

    @property
    def fault(self):
        return None

    async def close(self):
        self.enabled = False  # simulated pose retained; no physical torque exists
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None


class HardwareArms:
    simulation = False
    def __init__(self):
        from almond_axol.constants import URDF_PATH
        self.model = Model(URDF_PATH)
        # Excluding grippers prevents enable/calibration from opening the jaws.
        from almond_axol.settings import load_store, shared_config
        from almond_axol.teleop.config import VRTeleopConfig
        self.reset_config = shared_config(VRTeleopConfig, "teleop", "teleop", store=load_store())
        validate_reset_config(self.reset_config)
        # SDK hardware ceilings permit the commissioned native reset. Ordinary
        # trajectories retain their existing 0.1 rad/s and 0.2 rad/s² limits.
        self.robot = self.pose_robot()
        if not hasattr(self.robot, "_link"):
            raise RuntimeError("The installed Rust arm controller is required; no SDK upgrade was attempted")
        self.enabled = False
        self.gate = asyncio.Lock()
        self.feedback_seen = {}
        self.rest_watchdog = None
        self.reset_core = None
        self.gravity_hold = False
        self.policy_enabled = False
        self.grippers = np.ones(2)
        self.gripper_target = np.ones(2)
        self.wrist_reference = None
        self.released_arm = None
        self.passive_robot = None
        self.passive_origin = None
        self.release_confirmed = False
        self.startup_inspection = None

    def pose_robot(self, side=None):
        from almond_axol.robot import Axol
        from almond_axol.constants import ARM_JOINTS
        channels = {} if side is None else {("right_channel" if side == "left" else "left_channel"): None}
        return Axol(left_joints=ARM_JOINTS, right_joints=ARM_JOINTS,
                    max_vel=self.reset_config.teleop_max_vel,
                    max_accel=self.reset_config.teleop_max_accel, watchdog_ms=150.0, **channels)

    @staticmethod
    def isolated_channel(robot, side):
        if side not in ("left", "right"):
            raise ValueError("Unknown isolated arm")
        other = "right" if side == "left" else "left"
        arm = getattr(robot, side)
        if arm is None or getattr(robot, other) is not None:
            raise RuntimeError(f"SDK did not isolate the {side} arm; verify channel configuration")
        return arm

    async def release_torque(self, side=None):
        from almond_axol.robot import Axol
        async with self.gate:
            self.gravity_hold = False
            self.wrist_reference = None
            self.feedback_seen.clear()
            if side == "restore":
                self.robot = self.pose_robot()
                self.released_arm = None
                self.release_confirmed = False
                return
            if side is not None:
                if self.released_arm not in (None, side):
                    raise ValueError("Restore both-arm controls before releasing the other arm")
                self.released_arm = side
                self.release_confirmed = False
            # Use a fresh maintenance owner after the previous core has closed.
            channels = {} if side is None else {("right_channel" if side == "left" else "left_channel"): None}
            maintenance = Axol(**channels)
            try:
                await maintenance.connect()
                if side is not None:
                    self.isolated_channel(maintenance, side)
                elif maintenance.left is None or maintenance.right is None:
                    raise RuntimeError("The requested arm channels are required to release torque")
                await maintenance.disable()
            finally:
                await maintenance.disconnect()
            self.released_arm = side
            self.release_confirmed = side is not None
            active = None if side is None else "right" if side == "left" else "left"
            self.robot = self.pose_robot(active)
            self.enabled = False
            self.policy_enabled = False

    async def open(self):
        self.startup_inspection = None
        if self.released_arm is not None:
            if not self.release_confirmed:
                raise RuntimeError("Torque release was not confirmed; retry recovery before using joint controls")
            self.passive_origin = None
            await self.robot.connect()
            active_side = "right" if self.released_arm == "left" else "left"
            active = self.isolated_channel(self.robot, active_side)
            await active.resolve_joint_offsets()
            self.passive_robot = self.pose_robot(self.released_arm)
            await self.passive_robot.connect()
            passive = self.isolated_channel(self.passive_robot, self.released_arm)
            try:
                await passive.resolve_joint_offsets()
            except Exception as error:
                try:
                    sample = np.asarray((await active.get_positions())[:7], dtype=float)
                    if sample.shape != (7,) or not np.isfinite(sample).all():
                        raise ValueError("Invalid joint feedback")
                    angles = ", ".join(f"{angle:+.1f}°" for angle in np.rad2deg(sample))
                    diagnostic = f" {active_side.capitalize()} arm read-only snapshot: {angles}."
                    if "Cannot tell which end stop WRIST_3 was zeroed at" in str(error):
                        diagnostic += await self.released_wrist_diagnostics(passive, active_side, active)
                except Exception:
                    diagnostic = ""
                raise RuntimeError(
                    f"{self.released_arm.capitalize()} arm angle unresolved; movement is blocked until its clearance can be verified: {error}.{diagnostic}"
                ) from error
            return
        await self.robot.connect()
        if self.robot.left is None or self.robot.right is None:
            raise RuntimeError("Both arm channels must be configured for this release")
        from wrist_reference import restore
        try:
            self.wrist_reference = await restore(self.robot, self.model)
        except ValueError as error:
            if "Cannot tell which end stop WRIST_3 was zeroed at" not in str(error):
                raise
            # Both channels remain read-only. A default-session startup error
            # should show the same occupancy evidence as an explicit release.
            details = await self.released_wrist_diagnostics(self.robot.right, "left", self.robot.left)
            raise ValueError(f"{str(error).rstrip('.')}. {details.strip()}") from error

    async def released_wrist_diagnostics(self, passive, active_side, active):
        # Diagnostic only. A clear stationary snapshot does not authorize hold,
        # movement or a future route.
        from importlib.metadata import version
        from almond_axol.constants import ARM_JOINTS, Joint
        from almond_axol.motor import MotorStatus
        from preparation_geometry import ReleasedWristClearance
        try:
            if version("almond-axol") != "0.2.48":
                return " Released-wrist geometry diagnostics require the qualified SDK version."
            unknown = {Joint.WRIST_3}
            await passive.resolve_joint_offsets(set(ARM_JOINTS) - unknown)
            if passive._unresolved_offsets != unknown:
                return " Unable to verify the other six released-arm joint references."
            joints = (Joint.SHOULDER_1, Joint.SHOULDER_2, Joint.SHOULDER_3,
                      Joint.ELBOW, Joint.WRIST_1, Joint.WRIST_2)
            motors = [passive.motors[joint] for joint in joints]
            async def sample_joint(joint, motor):
                position = await motor.get_position()
                status = await motor.get_error_code()
                if status not in (MotorStatus.OK, MotorStatus.DISABLED):
                    raise RuntimeError(f"{joint.name} feedback reports {status!s}")
                return position

            samples = await asyncio.wait_for(asyncio.gather(
                active.get_positions(), *(sample_joint(joint, motor) for joint, motor in zip(joints, motors))),
                timeout=.100)
            active_pose, raw = np.asarray(samples[0][:7], dtype=float), samples[1:]
            upstream = np.asarray(raw, dtype=float) + passive._joint_offsets[:6]
            if (active_pose.shape != (7,) or upstream.shape != (6,)
                    or not np.isfinite(active_pose).all() or not np.isfinite(upstream).all()):
                raise ValueError("Invalid partial arm feedback")
            self.startup_inspection = dict(version=1, active_side=active_side, active=active_pose.tolist(),
                                           passive_proximal=upstream.tolist(), missing_joint="wrist_3")
            ReleasedWristClearance(self.model, active_side).verify(active_pose[None, :], upstream, [0.])
        except Exception as error:
            return f" Stationary cross-arm diagnostic blocked: {error}."
        return " Stationary cross-arm diagnostic clear for the full wrist range. Movement authorization is separate."

    async def enable(self):
        async with self.gate:
            self.feedback_seen.clear()
            await self.robot.enable(hold=True)
            self.enabled = True
            original = self.robot._link.on_feedback
            def feedback(side, slots):
                if original is not None:
                    original(side, slots)
                now = time.monotonic()
                for slot, value in slots.items():
                    self.feedback_seen[(side, slot)] = min(now, value[3])
            self.robot._link.on_feedback = feedback
            # Allow the installed core's next feedback packet to populate ages.
            await asyncio.sleep(.025)

    async def enable_policy(self):
        if self.released_arm is not None:
            raise ValueError("Restore both-arm controls before enabling a task")
        from almond_axol.robot import Axol
        # Single-owner acknowledged handoff; the old core preserves holding torque.
        async with self.gate:
            await self.robot.disconnect()
            self.enabled = False
            self.policy_enabled = False
            self.wrist_reference = None
            self.feedback_seen.clear()
            self.robot = Axol(max_vel=self.reset_config.teleop_max_vel,
                              max_accel=self.reset_config.teleop_max_accel, watchdog_ms=150.)
            await self.robot.connect()
            from wrist_reference import restore
            self.wrist_reference = await restore(self.robot, self.model)
        await self.enable()  # explicit operator action; cold grippers may calibrate/open
        self.policy_enabled = True
        await self.read()
        self.gripper_target = self.grippers.copy()

    async def read(self):
        async with self.gate:
            if self.released_arm is None:
                left, right = await self.robot.get_positions()
            else:
                began = time.monotonic()
                try:
                    (left, right), (passive_left, passive_right) = await asyncio.wait_for(
                        asyncio.gather(self.robot.get_positions(), self.passive_robot.get_positions()), .100)
                except asyncio.TimeoutError as error:
                    raise RuntimeError("Fresh feedback from both isolated channels is required") from error
                if self.released_arm == "left":
                    left, passive = passive_left, passive_left
                else:
                    right, passive = passive_right, passive_right
                if passive is None or time.monotonic() - began > .100:
                    raise RuntimeError("Fresh released-arm feedback is required")
                passive = np.asarray(passive[:7], dtype=float)
                if not np.isfinite(passive).all():
                    raise RuntimeError("Invalid released-arm feedback")
                if self.passive_origin is None:
                    self.passive_origin = passive.copy()
                elif np.max(np.abs(passive - self.passive_origin)) > math.radians(.25):
                    raise RuntimeError("Released arm moved; support it and reconnect telemetry")
            if left is None or right is None:
                raise RuntimeError("Both arms must report positions")
            q = np.concatenate((left[:7], right[:7])).astype(float)
            if self.policy_enabled:
                self.grippers = np.array([left[7], right[7]], dtype=float)
                if not np.isfinite(self.grippers).all() or np.any(self.grippers<0) or np.any(self.grippers>1):
                    raise RuntimeError("Normalized gripper telemetry unavailable")
            active_sides = (1,) if self.released_arm == "left" else (0,) if self.released_arm == "right" else (0, 1)
            age = (max(time.monotonic() - self.feedback_seen.get((side, slot), 0)
                       for side in active_sides for slot in range(8 if self.policy_enabled else 7)) if self.enabled else 0.0)
            return q, age

    async def command_selected_arm(self, side, joints):
        if (self.released_arm != ("right" if side == "left" else "left")
                or not self.release_confirmed or self.policy_enabled or not self.enabled):
            raise RuntimeError("Single-arm hold and confirmed opposite torque release required")
        self.isolated_channel(self.robot, side)
        joints = np.asarray(joints, dtype=float)
        if joints.shape != (7,) or not np.isfinite(joints).all():
            raise ValueError("Seven finite active-arm targets required")
        # This SDK owner was created with ARM_JOINTS only. Its unused jaw
        # slot is required by the SDK motion_control packet format.
        target = np.append(joints, 0.).astype(np.float32)
        await self.robot.motion_control(left=target if side == "left" else None,
                                        right=target if side == "right" else None)

    async def command(self, q):
        if self.released_arm is not None:
            self.model.validate_vector(np.asarray(q))
            side = "right" if self.released_arm == "left" else "left"
            await self.command_selected_arm(side, q[7:] if side == "right" else q[:7])
            return
        left = np.r_[q[:7], self.gripper_target[0] if self.policy_enabled else 0].astype(np.float32)
        right = np.r_[q[7:], self.gripper_target[1] if self.policy_enabled else 0].astype(np.float32)
        await self.robot.motion_control(left=left, right=right)

    def commanded_target(self):
        # Diagnostic-only cache read: detect SDK clipping or silently dropped targets.
        try:
            robot=self.robot._robot
            values=[np.asarray(arm._last_q_commanded,dtype=float) for arm in (robot.left,robot.right)]
            if any(q.ndim!=1 or len(q)<7 or not np.isfinite(q[:7]).all() for q in values):return None
            return np.concatenate([q[:7] for q in values])
        except (AttributeError,TypeError,ValueError):return None

    def begin_rest_guard(self, threshold):
        from almond_axol.robot.control import ContactWatchdog
        if not hasattr(self.robot, "torque_residuals"):
            raise RuntimeError("SDK torque contact guard unavailable; reset refused")
        if type(threshold) not in (int, float) or not math.isfinite(threshold) or threshold <= 0:
            raise ValueError("A positive reset contact threshold is required")
        self.rest_watchdog = ContactWatchdog(threshold)

    def rest_contact(self):
        values = self.robot.torque_residuals()
        if any(q is None or np.asarray(q).shape != (7,) or not np.all(np.isfinite(q)) for q in values):
            raise RuntimeError("Reset torque feedback unavailable")
        return self.rest_watchdog.update(values)

    def begin_native_reset(self, plan, measured):
        from almond_axol.teleop.core import VRTeleopCore
        import logging
        if plan.get("reset_profile") != reset_profile(self.reset_config):
            raise ValueError("SDK reset configuration changed; reconnect and plan again")
        path = np.asarray(plan["path"], dtype=float)
        if path.ndim != 2 or path.shape[1] != 14 or not np.all(np.isfinite(path)):
            raise ValueError("Invalid SDK reset playback path")
        if plan.get("rate") != RATE or len(path) > 30 * RATE + 1:
            raise ValueError("Unsupported SDK reset playback rate or duration")
        for q in path:
            self.model.validate(q)
        core = VRTeleopCore(self.reset_config, logging.getLogger("axol-controller.reset"), lambda _: None)
        core.set_solution(path[-1], list(range(7)), list(range(7,14)))
        core.seed_filters(np.r_[measured[:7],0.], np.r_[measured[7:],0.])
        core.set_startup_trajectory(list(path[1:]))
        core._last_cmd = np.r_[measured[:7],0.,measured[7:],0.].astype(np.float32)
        self.reset_core = core

    def next_native_reset(self):
        out = self.reset_core.compute_output()
        if out is None:
            raise RuntimeError("Native SDK reset emitted no command")
        return np.r_[out[:7],out[8:15]], not self.reset_core.reset_interp.is_active()

    def cancel_native_reset(self):
        if self.reset_core is not None:
            self.reset_core.cancel_reset()
        self.reset_core = None

    async def contact_hold(self):
        self.cancel_native_reset()
        self.gravity_hold = True
        await self.robot.gravity_compensate(kd=self.reset_config.reset_gravity_comp_kd)

    @property
    def fault(self):
        return self.robot.fault or self.robot.limp

    async def close(self):
        async with self.gate:
            # Deliberately preserve torque, including SDK fault/limp semantics.
            try:
                await self.robot.disconnect()
                self.enabled = False
            finally:
                if self.passive_robot is not None:
                    await self.passive_robot.disconnect()
                    self.passive_robot = None


@dataclass(frozen=True)
class State:
    phase: str = "readonly"
    generation: str | None = None
    epoch: int = 0
    sequence: int = 0
    measured: tuple = ()
    seen: float = 0
    last_authority: float = 0
    started: float = 0
    reset_tick_slot: int = -1
    reset_finished: bool = False
    plan: dict | None = None
    fault: str | None = None
    baseline: tuple | None = None
    reason: str = "Read only; enable arms explicitly"


class PlanningSession:
    """Serial numerical worker; cancellation discards the entire process tree."""
    def __init__(self, simulation, binding=None):
        self.simulation = simulation
        self.binding = binding
        self.elbow_speed = None
        self.process = None
        self.lock = asyncio.Lock()

    async def terminate(self):
        process, self.process = self.process, None
        if process is None:
            return
        if os.name != "nt":
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        elif process.returncode is None:
            killer = await asyncio.create_subprocess_exec("taskkill", "/PID", str(process.pid), "/T", "/F",
                stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
            await killer.wait()
            if process.returncode is None:
                try:
                    process.kill()
                except ProcessLookupError:
                    pass
        await process.wait()

    async def request(self, request, upload=None):
        if upload is not None:
            request = dict(request, desktop_bytes=len(upload))
        if self.elbow_speed is not None:
            request = dict(request, elbow_speed=self.elbow_speed)
        if self.binding is not None:
            request = dict(request, execution_binding=self.binding())
        async with self.lock:
            try:
                if self.process is None or self.process.returncode is not None:
                    await self.terminate()
                    args = [sys.executable, "-u", str(Path(__file__).with_name("planning_worker.py")), "--server"]
                    if self.simulation:
                        args.append("--simulate")
                    launching = asyncio.create_task(asyncio.create_subprocess_exec(*args, stdin=asyncio.subprocess.PIPE,
                        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL,
                        limit=32*1024*1024, start_new_session=(os.name != "nt")))
                    try:
                        self.process = await asyncio.shield(launching)
                    except asyncio.CancelledError:
                        self.process = await launching
                        raise
                identity = str(uuid.uuid4())
                self.process.stdin.write(json.dumps(dict(request, request_id=identity), allow_nan=False).encode()+b"\n")
                if upload is not None:
                    self.process.stdin.write(upload)
                await asyncio.wait_for(self.process.stdin.drain(), 3)
                from planner_wire import read_response
                result = await read_response(self.process.stdout,
                    (32 if request.get("action",{}).get("kind","").startswith("preparation_") else 8)*1024*1024)
                if result.get("request_id") != identity:
                    raise ValueError("Stale/reordered planner response")
                return result
            except BaseException:
                await self.terminate()
                raise

    async def close(self):
        async with self.lock:
            await self.terminate()


class ArmController:
    def __init__(self, backend, interlock, clock=time.monotonic, remote_authority_required=False, remote_timeout_ms=500):
        self.backend = backend
        self.interlock = interlock
        self.clock = clock
        self.remote_authority=RemoteAuthority(clock,remote_authority_required,remote_timeout_ms)
        self.state = State()
        # Hardware receives its operating threshold from the managing desktop.
        configured = os.environ.get("AXOL_TRACKING_TENTHS", "20" if backend.simulation else "")
        if not configured.isascii() or not configured.isdigit() or not 10 <= int(configured) <= 30:
            raise ValueError("App must supply a live tracking tolerance of 10 to 30 tenths of a degree")
        self.live_tracking_degrees = int(configured) / 10
        self.arm_height_readout = (None, -math.inf, None)
        self.operation = None  # at most one enabling/planning resource
        self.navigation_pose = None
        from preparation import Preparation
        self.preparation = Preparation(self)
        self.target = None     # latest target only, never a network trajectory queue
        self.command_faulted = False
        self.command_gate = asyncio.Lock()
        self.last_tick = clock()
        self.planner_warmup = None
        self.quic_policy = os.environ.get("AXOL_QUIC_POLICY") == "1"
        self.desktop_profile = None
        self.desktop_warmup_error = None
        self.closed = False
        self.planning_session = PlanningSession(backend.simulation, lambda: dict(generation=self.state.generation, epoch=self.state.epoch))
        self.policy_observation = None
        self.policy_delivery = None
        self.policy_sent_plan = None
        self.policy_initialized = False
        from operator_control import OperatorControl
        self.operator = OperatorControl(self)
        self.tasks = TaskExecutor(self)

    def readonly_reason(self, q, reason):
        # Reading a measured angle grants no motor authority. Keep readings visible
        # at an encoder boundary. Planning projects small reading offsets to
        # legal targets; moving commands still enforce the strict model limits.
        prefix = "Read only; measured pose outside planning limits: "
        margin = f"{math.degrees(MEASURED_LIMIT_TOLERANCE):.1f}-degree sensor tolerance"
        try:
            self.backend.model.validate(q)
        except ValueError as error:
            try:
                self.backend.model.validate_measured(q)
            except ValueError:
                return prefix + str(error) + f"; exceeds {margin}; Enable blocked"
            return prefix + str(error) + f"; within {margin}; Enable/Hold and boundary-adjusted planning available"
        return State().reason if reason.startswith(prefix) else reason

    async def claim(self):
        if self.state.generation is not None:
            raise ValueError("Another controller owns the arms")
        self.closed = False
        self.command_faulted = False
        from preparation import Preparation
        self.preparation = Preparation(self)
        self.policy_initialized = False
        from operator_control import OperatorControl
        self.operator = OperatorControl(self)
        self.state = State(phase="connecting", generation=str(uuid.uuid4()), epoch=self.state.epoch + 1)
        self.desktop_profile = None
        self.desktop_warmup_error = None
        try:
            await self.backend.open()
            q, age = await self.backend.read()
            self.backend.model.validate_vector(q)
            fault = self.backend.fault
            self.state = replace(self.state, phase="faulted" if fault else "readonly", fault=fault,
                                 measured=tuple(q), seen=self.clock()-age,
                                 baseline=tuple(q) if self.backend.simulation else None,
                                 reason=str(fault) if fault else self.readonly_reason(q, self.state.reason))
            reference = getattr(self.backend, "wrist_reference", None)
            if reference is not None:
                self.tasks.diagnostic("wrist_reference_restored", **reference)
                if not fault:
                    self.state = replace(self.state, reason=self.state.reason + "; verified right wrist reference restored")
            self.planner_warmup = asyncio.create_task(self.warm_planner())
        except Exception as error:
            self.state = replace(self.state, phase="faulted", fault=str(error), reason=str(error))

    async def warm_planner(self):
        try:
            began = self.clock()
            result = await self.planning_session.request(dict(warmup=True))
            if not result.get('ok'):
                raise ValueError(result.get('error', 'Planner warmup failed'))
            self.desktop_profile = result.get('profile')
            self.tasks.diagnostic('planner_warmed', seconds=self.clock()-began,
                                  worker_seconds=result.get('worker_seconds'),stages=result.get('timings'))
            self.interlock.publish_snapshot('.planner',dict(phase='ready',generation=self.state.generation,
                worker_seconds=result.get('worker_seconds'),stages=result.get('timings'),seen=self.clock()))
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self.desktop_warmup_error = str(error)
            self.tasks.diagnostic('planner_warmup_failed', reason=str(error))
            self.interlock.publish_snapshot('.planner',dict(phase='failed',generation=self.state.generation,
                code='planner_warmup_failed',seen=self.clock()))

    def stop(self, reason):
        pose_plan = self.state.plan if self.state.plan and self.state.plan.get("preparation_profile") else None
        self.operator.revoke()
        self.remote_authority.revoke()
        self.preparation.interrupt(reason)
        task_run = (self.tasks.run or {}).get("id")
        task_diagnostics = self.tasks.continuous() or self.tasks.sequential()
        self.tasks.diagnostic("stop",reason=reason)
        self.tasks.cancel()
        state = self.state
        self.policy_observation = None
        # A watchdog stop may be followed by an in-flight Stop command before
        # the next acknowledgement. Keep the first pose stop receipt until sent.
        if self.policy_delivery is None or self.policy_delivery.get("kind") != "task_motion_diagnostics":
            self.policy_delivery = None
        if getattr(self.backend,"policy_enabled",False):
            self.backend.gripper_target = self.backend.grippers.copy()
        self.navigation_pose = None
        self.interlock.publish_snapshot('.navigation', {'phase': 'stopped', 'seen': self.clock()})
        cancel = getattr(self.backend, "cancel_native_reset", None)
        if cancel is not None:
            cancel()
        if state.phase in ("planning", "ready") and self.operation is not None:
            self.operation.cancel()
        if state.measured:
            self.target = np.asarray(state.measured)
        phase = ("faulted" if state.fault else "enabling" if state.phase == "enabling"
                 else "holding" if self.backend.enabled else "readonly")
        self.state = replace(state, epoch=state.epoch+1, phase=phase, plan=None,
                             last_authority=0, reason=reason)
        if task_run is not None:
            self.policy_delivery = dict(kind="task_failed",run_id=task_run,reason=reason,**(dict(diagnostics=list(self.tasks.trace)[-24:]) if task_diagnostics else {}))
        elif pose_plan is not None:
            # Preserve the triggering targets before Stop replaces them with hold.
            # A diagnostic receipt grants no authority and survives operator-token revocation.
            self.policy_delivery = dict(kind="task_motion_diagnostics",generation=state.generation,
                epoch=self.state.epoch,plan_id=pose_plan["id"],request_id=pose_plan.get('operator_request_id'),
                reason=reason,diagnostics=list(self.tasks.trace)[-24:])

    async def enable(self, policy=False, notify=True):
        generation, epoch = self.state.generation, self.state.epoch
        operation = "initialize_grippers" if policy else "enable_hold"
        began = self.clock()
        try:
            if "AXOL_JETSON_PREVIEW" in os.environ and os.environ.get("AXOL_JETSON_NAMED_EXECUTION") != "1":
                raise ValueError("Jetson named-pose preview mode does not enable motors")
            deadline = self.clock() + 3
            while not self.interlock.stationary():
                if self.clock() >= deadline:
                    raise RuntimeError("Base has not confirmed stationary/parked status")
                await asyncio.sleep(.02)
            # SDK disconnect removes the realtime command sinks. Join any
            # in-flight hold command before replacing/enabling that SDK, and
            # keep the same gate through the new measured hold target.
            async with self.command_gate:
                if (self.closed or self.state.generation != generation
                        or self.state.epoch != epoch):
                    return
                if self.state.fault or self.command_faulted:
                    raise RuntimeError(self.state.fault or "SDK command failed; reconnect before enabling")
                # Re-read after parking and joining the command, rather than
                # enabling from the snapshot that accepted the request.
                q, age = await self.backend.read()
                self.backend.model.validate_measured(q)
                if age > .100:
                    raise ValueError("Arm telemetry is stale")
                if self.backend.fault:
                    raise RuntimeError(self.backend.fault)
                self.tasks.diagnostic("sdk_enable_started", operation=operation,
                                      epoch=epoch, grippers_initialized=self.policy_initialized)
                if policy:
                    await self.backend.enable_policy()
                    self.policy_initialized = True
                    if notify:self.policy_delivery = {"kind":"initialized"}
                else:
                    await self.backend.enable()
                q, age = await self.backend.read()
                self.backend.model.validate_measured(q)
                self.target = q.copy()
                self.state = replace(self.state, phase="holding", measured=tuple(q), seen=self.clock()-age,
                                     plan=None, reason=("Holding measured pose; no movement authorized" if self.state.baseline is not None else "Holding measured pose; choose a joint/hand plan or optional VR baseline reset"))
                self.tasks.diagnostic("sdk_enable_completed", operation=operation,
                                      seconds=self.clock()-began, grippers_initialized=self.policy_initialized)
        except Exception as error:
            self.tasks.diagnostic("sdk_enable_failed", operation=operation,
                                  seconds=self.clock()-began, reason=str(error))
            self.state = replace(self.state, phase="faulted", fault=str(error), reason=str(error), plan=None)

    async def make_plan(self, action, epoch, planner="sdk", extra_checks=True):
        try:
            request = {"start": list(self.state.measured), "action": action, "planner": planner,
                       "extra_checks": extra_checks,
                       "baseline": list(self.state.baseline) if self.state.baseline is not None else None}
            result = await self.planning_session.request(request)
            if not result["ok"]:
                raise ValueError(result["error"])
            plan = dict(result["plan"], id=str(uuid.uuid4()), epoch=epoch)
            if self.state.epoch == epoch and self.state.phase == "planning":
                if self.backend.model.id != plan["model_id"]:
                    raise ValueError("Planner/model mismatch")
                released = getattr(self.backend, "released_arm", None)
                if released is not None:
                    inactive = slice(0, 7) if released == "left" else slice(7, 14)
                    path = np.asarray(plan["path"], dtype=float)
                    if (plan.get("native_reset") or plan.get("policy") or path.ndim != 2 or path.shape[1] != 14
                            or not np.all(np.isfinite(path))
                            or not np.allclose(path[:, inactive], np.asarray(request["start"])[inactive], atol=1e-6, rtol=0)):
                        raise ValueError("Single-arm plan changes the released arm")
                    plan["single_arm"] = True
                adjustments = plan.get("boundary_adjustments", [])
                details = "; ".join(
                    f"{item['joint']} {item['measured_deg']:.3f}° → {item['planned_deg']:.3f}° ({item['source']})"
                    for item in adjustments)
                reason = ("MathNet IK: review plan, then click Start" if planner == "mathnet"
                          else "App F# planner: review plan, then click Start" if plan.get('planner') == 'fsharp'
                          else "SDK planner: review plan, then click Start")
                if plan.get("baseline") == "vr_settled_rest":
                    reason = "Native SDK VR reset: review both arms, then click Start"
                if planner == "mathnet":
                    reason += "; continuous timing; " + ("full geometry audit" if extra_checks else "required checks only")
                if details:
                    reason += "; sensor boundary adjustments: " + details
                self.state = replace(self.state, phase="ready", plan=plan, reason=reason)
                if plan.get("preparation_profile"): self.preparation.planned(plan)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            if self.state.epoch == epoch:
                self.state = replace(self.state, phase="holding", plan=None, reason=f"Plan rejected: {error}")
                if action.get("kind","").startswith("preparation_"): self.preparation.failed(str(error))

    async def tick(self):
        now = self.clock()
        if self.state.generation is None or self.closed or self.state.phase in ("connecting", "enabling"):
            return
        gap = now - self.last_tick
        self.last_tick = now
        if self.backend.enabled and self.backend.fault and self.state.fault is None:
            self.state = replace(self.state, fault=self.backend.fault)
            self.stop("SDK fault/limp; operator intervention required")
        if self.state.phase == "moving":
            paused, expiry = self.remote_authority.motion_tick(
                gap, now-self.state.seen, now-self.state.started,
                bool(self.state.plan.get("native_reset")), self.state.last_authority)
            if paused is None:
                paused = self.interlock.stationary_error()
            if paused is not None:
                if expiry is not None:
                    self.tasks.diagnostic("authority_deadline_missed",
                        plan_id=self.state.plan["id"], budget_ms=self.remote_authority.timeout_ms,
                        feedback_age_ms=(now-self.state.seen)*1000, loop_gap_ms=gap*1000, **expiry)
                self.stop("Motion paused: " + paused)
            else:
                plan = self.state.plan
                if plan.get("rest_contact_threshold") is not None:
                    try:
                        contact = self.backend.rest_contact()
                        if contact is not None:
                            hold = getattr(self.backend, "contact_hold", None)
                            if hold is not None and not plan.get("policy"):
                                await hold()
                            raise RuntimeError(f"SDK contact guard: {contact[0]} residual {contact[1]:.1f}; inspect before reconnecting")
                    except Exception as error:
                        self.state = replace(self.state, fault=str(error))
                        self.stop(str(error))
                        return
                if plan.get("task") is True:
                    self.tasks.advance(now)
                    finished = False
                elif plan.get("native_reset"):
                    # Status/pulse commands also call tick: advance at most once
                    # per 120 Hz time slot, without skipping SDK waypoints.
                    slot = int((now-self.state.started)*RATE)
                    if slot > self.state.reset_tick_slot:
                        self.target, finished = self.backend.next_native_reset()
                        self.state = replace(self.state, reset_tick_slot=slot, reset_finished=finished)
                    else:
                        finished = self.state.reset_finished
                else:
                    index = self.preparation.path_index(plan) if plan.get("preparation_profile") else min(int((now-self.state.started)*RATE), len(plan["path"])-1)
                    if index is None:return
                    previous_target = self.target
                    self.target = np.asarray(plan["path"][index])
                    if plan.get("preparation_profile"):
                        last_id,last_at=getattr(self,'pose_tracking_sample',(None,float('-inf')))
                        if last_id!=plan['id'] or now-last_at>=.25:
                            self.pose_tracking_sample=(plan['id'],now)
                            sdk_target=getattr(self.backend,'commanded_target',lambda:None)()
                            self.tasks.diagnostic('joint_tracking_sample',plan_id=plan['id'],elapsed_s=now-self.state.started,
                                measured_deg=np.rad2deg(self.state.measured).tolist(),
                                target_deg=np.rad2deg(self.target).tolist(),
                                sdk_target_deg=np.rad2deg(sdk_target).tolist() if sdk_target is not None else None,
                                feedback_age_ms=(now-self.state.seen)*1000)
                    joint = None
                    if plan.get("policy") or plan.get("preparation_profile") or plan.get("single_arm"):
                        joint, _ = self.remote_authority.tracking(self.state.measured, self.target, self.live_tracking_degrees)
                    if joint is not None:
                        measured = math.degrees(self.state.measured[joint])
                        target = math.degrees(self.target[joint])
                        name = self.backend.model.names[joint]
                        self.tasks.diagnostic("joint_tracking_failure",plan_id=plan["id"],joint=name,joint_index=joint,
                            measured_deg=measured,target_deg=target,error_deg=abs(measured-target),tracking_limit_deg=self.live_tracking_degrees,
                            command_step_deg=math.degrees(float(np.max(np.abs(self.target-previous_target)))) if previous_target is not None else None,
                            path_index=index,elapsed_s=now-self.state.started,
                            feedback_age_ms=(now-self.state.seen)*1000,loop_gap_ms=gap*1000)
                        kind = "Single-arm" if plan.get("single_arm") else "Preparation" if plan.get("preparation_profile") else "Policy"
                        self.stop(f"{kind} joint tracking error exceeds {self.live_tracking_degrees:g} degrees: {name} {abs(measured-target):.2f} deg "
                                  f"(measured {measured:.2f}, target {target:.2f}; feedback {(now-self.state.seen)*1000:.1f} ms)")
                        return
                    if plan.get("policy"):
                        self.backend.gripper_target = np.asarray(plan["path16"][index])[GRIP_SLOTS]
                    finished = now-self.state.started > plan["duration"]
                if finished and plan.get("policy"):
                    if (np.max(np.abs(np.asarray(self.state.measured)-plan["target"])) > math.radians(2)
                        or np.max(np.abs(self.backend.grippers-np.asarray(plan["native_target"])[GRIP_SLOTS]))>.03):
                        self.stop("Policy segment tracking failed; inspect before another cycle")
                    else:
                        self.target = np.asarray(self.state.measured)
                        self.backend.gripper_target = self.backend.grippers.copy()
                        self.policy_observation = None
                        self.state = replace(self.state,phase="holding",plan=None,reason="Policy segment complete; hold and acquire a NEW observation")
                        self.policy_delivery = {"kind":"segment_complete","id":plan["id"]}
                    finished = False
                if finished:
                    error = float(np.max(np.abs(np.asarray(self.state.measured)-plan["target"])))
                    recovery_ready = True
                    if plan.get('raised_ready_policy') is not None:
                        from raised_ready import complete
                        recovery_ready = complete(self.backend.model,self.state.measured,plan)
                    elif plan.get('surface_recovery_policy') is not None:
                        from surface_recovery import complete
                        recovery_ready = complete(self.backend.model,self.state.measured,plan)
                    clearance_error = None
                    if error <= math.radians(2) and plan.get('table_ready_goal_height') is not None:
                        try:
                            from task_surface_retarget import PATH_RESERVE
                            check_rows(self.backend.model, [self.state.measured], plan['table_ready_goal_height'] + PATH_RESERVE, surfaces=arm_surface_lows)
                        except ValueError as failure:
                            clearance_error = str(failure)
                    if error <= math.radians(2) and recovery_ready and clearance_error is None:
                        elapsed = max(0., now-self.state.started)
                        timing = f" · move took {elapsed:.1f} s" if plan.get("operator_request_id") else ""
                        self.state = replace(self.state, phase="holding", plan=None,
                                             baseline=tuple(plan["target"]) if plan.get("baseline") == "vr_settled_rest" else self.state.baseline,
                                             reason=f"Target reached; holding (max error {math.degrees(error):.2f}°){timing}")
                        if plan.get('preparation_binding',{}).get('operator_token') is not None:
                            self.preparation.stage='idle'
                            self.remote_authority.revoke()
                            start=np.asarray(plan['start'])
                            self.operator.event('pose_complete',plan_id=plan['id'],elapsed_seconds=elapsed,
                                measured_displacement_deg=math.degrees(float(np.max(np.abs(np.asarray(self.state.measured)-start)))),
                                requested_displacement_deg=math.degrees(float(np.max(np.abs(np.asarray(plan['target'])-start)))),
                                endpoint_error_deg=math.degrees(error))
                        elif plan.get("preparation_profile"): self.preparation.completed(plan)
                    elif now-self.state.started > plan["duration"]+5:
                        self.stop(clearance_error if clearance_error else
                                  "Raised Table ready did not achieve measured clearance; hold retained; inspect locally"
                                  if plan.get('raised_ready_policy') is not None else
                                  "Elbow splay did not achieve measured clearance; hold retained; inspect locally"
                                  if plan.get('surface_recovery_policy') == 'elbow_splay_v1' else
                                  "Recovery did not achieve measured clearance and 8 mm lift; hold retained; inspect locally"
                                  if plan.get('surface_recovery_policy') is not None else
                                  "Target not reached within 2° tolerance; inspect measured error")
        if self.state.phase == 'navigation':
            error = float(np.max(np.abs(np.asarray(self.state.measured)-self.target)))
            if self.state.fault or now-self.state.seen > .100 or error > math.radians(2):
                self.stop('Navigation hold revoked: stale arms, fault or tracking error above 2 degrees')
        if self.backend.enabled and getattr(self.backend, "gravity_hold", False):
            await self.backend.contact_hold()
            return
        if self.backend.enabled and self.target is not None and not self.command_faulted:
            if self.state.phase == "moving":
                self.backend.model.validate(self.target)
                surfaces = arm_surface_lows if (self.tasks.run or {}).get("solved_joint_version")==1 else task_surface_lows if (self.state.plan or {}).get("task") or (self.state.plan or {}).get("planner") == "axol_jetson" else lows
                try:
                    if (self.state.plan or {}).get('raised_ready_policy') is not None:
                        from raised_ready import check_live
                        check_live(self,self.state.plan,self.target)
                    elif (self.state.plan or {}).get('surface_recovery_policy') is not None:
                        from surface_recovery import check_live
                        check_live(self,self.state.plan,self.target)
                    elif (self.state.plan or {}).get('pose_retraction') is not None:
                        from pose_retraction import check_live
                        check_live(self,self.state.plan,self.target)
                    else:check_rows(self.backend.model,[self.state.measured,self.target],height_floor(self.state.plan or {}),surfaces=surfaces)
                except ValueError as error:
                    measured=np.asarray(self.state.measured)
                    target=np.asarray(self.target).copy()
                    plan_id=(self.state.plan or {}).get("id")
                    feedback_age_ms=(self.clock()-self.state.seen)*1000
                    self.stop(str(error))
                    measured_heights={name:float(value) for name,value in surfaces(self.backend.model,self.backend.model.transforms(measured))}
                    target_heights={name:float(value) for name,value in surfaces(self.backend.model,self.backend.model.transforms(target))}
                    measured_part=min(measured_heights,key=measured_heights.get)
                    target_part=min(target_heights,key=target_heights.get)
                    self.tasks.diagnostic('tip_height_violation',reason=str(error),
                        measured_part=measured_part,measured_height_m=measured_heights[measured_part],
                        target_part=target_part,target_height_m=target_heights[target_part],
                        plan_id=plan_id,
                        measured=measured.tolist(),target=target.tolist(),
                        measured_heights=measured_heights,
                        target_heights=target_heights,
                        feedback_age_ms=feedback_age_ms)
            else:
                self.backend.model.validate_measured(self.target)
            generation, epoch = self.state.generation, self.state.epoch
            target = np.asarray(self.target).copy()
            async with self.command_gate:
                if (self.command_faulted or self.closed or self.state.generation != generation
                        or self.state.epoch != epoch or self.target is None
                        or self.state.phase in ("connecting", "enabling")
                        or not np.array_equal(self.target, target)):
                    return
                try:
                    await self.backend.command(target)
                except Exception as error:
                    self.tasks.diagnostic("sdk_command_failed", phase=self.state.phase,
                                          epoch=self.state.epoch, reason=str(error))
                    self.command_faulted = True
                    if self.state.fault is None:
                        self.state = replace(self.state, fault=str(error))
                        self.stop("Arm command failed; inspect SDK status")
                    return
        self.operator.publish()
        self.preparation.publish()
        self.interlock.publish_snapshot('.navigation', {
            'phase': self.state.phase, 'arm_generation': self.state.generation,
            'pose_id': self.navigation_pose, 'enabled': self.backend.enabled,
            'seen': self.state.seen, 'fault': self.state.fault,
            'error_rad': float(np.max(np.abs(np.asarray(self.state.measured)-self.target))) if self.target is not None and self.state.measured else 0})

    async def read_state(self):
        if self.state.generation is None or self.closed or self.state.phase in ("connecting", "enabling"):
            return
        q, age = await self.backend.read()
        self.backend.model.validate_vector(q)
        if self.backend.enabled:
            self.backend.model.validate_measured(q)
        reason = (self.readonly_reason(q, self.state.reason)
                  if self.state.phase == "readonly" else self.state.reason)
        self.state = replace(self.state, measured=tuple(q), seen=self.clock()-age, reason=reason)
        self.tasks.record()

    def status(self):
        state = self.state
        now = self.clock()
        arm_heights = None
        if state.measured and now - state.seen <= .5:
            model = self.backend.model
            cached_model, cached_at, arm_heights = self.arm_height_readout
            if cached_model != model.id or now - cached_at >= .2:
                try:
                    arm_heights = lowest_arm_parts(model, state.measured)
                except (ValueError, KeyError, OSError):
                    arm_heights = None
                self.arm_height_readout = (model.id, now, arm_heights)
        preview = ({key: value for key, value in state.plan.items() if key not in ("path","path16","velocity16","acceleration16","links","preparation_preview","task_trajectory","surface_repair")}
                   if state.plan is not None else None)
        if preview is not None and state.phase == "moving" and preview.get("operator_request_id"):
            preview["elapsed_seconds"] = max(0., now-state.started)
        error = (float(np.max(np.abs(np.asarray(state.measured)-self.target)))
                 if state.measured and self.target is not None else 0)
        return {"generation": state.generation, "epoch": state.epoch, "phase": state.phase,
                "enabled": self.backend.enabled, "mode_active": self.interlock.locked,
                "baseline_initialized": state.baseline is not None,
                "measured": list(state.measured), "target": self.target.tolist() if self.target is not None else list(state.measured),
                "age_ms": max(0, (now-state.seen)*1000), "error_rad": error,
                "lowest_arm_parts": arm_heights,
                "model_id": self.backend.model.id, "joint_names": self.backend.model.names,
                "simulation": self.backend.simulation, "plan": preview, "fault": state.fault, "reason": state.reason}

    def apply_motion_guards(self, kind, message):
        tracking = message.get("tracking_tenths")
        endpoint = message.get("endpoint_degrees")
        elbow = message.get("elbow_speed")
        if (type(tracking) is not int or not 10 <= tracking <= 30
                or type(endpoint) not in (int, float) or not .10 <= endpoint <= 1.
                or type(elbow) not in (int, float) or elbow not in [i / 1000 for i in range(10, 51, 5)]):
            raise ValueError("Invalid motion guard settings")
        if self.tasks.run is not None or self.state.phase in ("planning", "moving"):
            raise ValueError("Finish the active operation before applying motion guards")
        if (kind in ("start", "task_operator_stereo_move", "task_operator_splay_move")
                and elbow != self.planning_session.elbow_speed):
            raise ValueError("Motion settings changed since preview; plan the move again")
        self.live_tracking_degrees = tracking / 10
        self.tasks.endpoint_joint_tolerance = endpoint
        self.planning_session.elbow_speed = elbow

    async def handle(self, message):
        sequence = message.get("sequence", 0)
        error = None
        valid_session = False
        accepted_session = False
        try:
            if message.get("version") != 1 or type(message.get("version")) is not int:
                raise ValueError("Unsupported protocol")
            if message.get("generation") != self.state.generation or self.state.generation is None:
                raise ValueError("Wrong connection generation")
            if type(sequence) is not int or sequence <= self.state.sequence:
                raise ValueError("Stale or invalid sequence")
            self.state = replace(self.state, sequence=sequence)
            accepted_session = True
            # Expire before a delayed pulse can renew authority. A control-loop
            # failure still takes the normal Stop path, including for old pulses.
            await self.tick()
            valid_session = True
            kind = message.get("kind")
            guarded = isinstance(kind, str) and kind.startswith("guarded_")
            if guarded:
                kind = kind.removeprefix("guarded_")
                if kind not in ("plan", "start", "task_begin", "task_return", "policy_review",
                                "task_operator_preview", "task_operator_pose", "task_operator_stereo_review",
                                "task_operator_stereo_move", "task_operator_splay_move", "task_preparation_start"):
                    raise ValueError("Unsupported guarded operation")
                message = dict(message, kind=kind)
            if "AXOL_JETSON_PREVIEW" in os.environ:
                read_only = kind in ("stop", "status", "task_capabilities", "task_operator_table", "task_operator_preview")
                if kind == "task_visualize_observe":
                    read_only = message.get("solved_joint_version") == 1 and self.desktop_profile is not None
                elif kind == "task_visualize_predict":
                    read_only = isinstance(message.get("solved_chunk"), dict) and message.get("actions") is None and message.get("cartesian") is None
                elif kind == "task_visualize_cancel":
                    read_only = True
                named_move = (kind in ("pulse", "task_freeze", "task_pause")
                              or kind == "task_operator_prepare" and message.get("mode") in ("arms", "wheels") and message.get("initialize_grippers") is False
                              or kind == "task_operator_pose" and message.get("destination") in ("vr_ready", "table_ready", "table_ready_splayed"))
                cleared_task = (
                    kind == "task_operator_prepare" and message.get("mode") == "arms"
                    and message.get("initialize_grippers") is True and message.get("solved_joint_version") == 1
                    and height_floor(message) is not None
                    or kind == "task_begin" and message.get("solved_joint_version") == 1
                    and message.get("desktop_plan_version") == 1
                    or (self.tasks.run or {}).get("solved_joint_version") == 1
                    and kind in ("task_observe", "task_pulse"))
                if not read_only and not (os.environ.get("AXOL_JETSON_NAMED_EXECUTION") == "1" and (named_move or cleared_task)):
                    raise ValueError("Command unavailable in the selected Jetson named-pose mode")
            released = getattr(self.backend, "released_arm", None)
            if released is not None:
                if kind not in ("stop", "status", "pulse", "plan", "start", "task_capabilities",
                                "task_operator_prepare", "task_operator_table"):
                    raise ValueError("Single-arm mode only permits joint nudges; restore both-arm controls first")
                if kind == "task_operator_prepare" and (message.get("mode") != "arms"
                        or message.get("initialize_grippers") is not False):
                    raise ValueError("Single-arm mode blocks wheel, lift and gripper initialization")
                if kind == "plan":
                    action = message.get("action")
                    if (not isinstance(action, dict) or action.get("kind") != "joint"
                            or action.get("side") != ("right" if released == "left" else "left")
                            or message.get("operator_direct") is not True):
                        raise ValueError("Only joint nudges on the powered arm are allowed")
            if guarded:
                if type(message.get("epoch")) is not int or message["epoch"] != self.state.epoch:
                    raise ValueError("Expired guard settings epoch")
                self.apply_motion_guards(kind, message)
            if kind == "stop":
                self.stop("Stopped; arm torque retained")
            elif kind == "status":
                # Status also retrieves task receipts. Preserve the former task-pulse
                # checks while an accepted run is waiting in hold or planning.
                if self.tasks.run is not None and self.remote_authority.required and self.state.phase != "moving":
                    try:
                        self.tasks.check_identity({"run_id":self.tasks.run["id"]})
                        if self.remote_authority.expired(self.state.last_authority):
                            raise ValueError(self.remote_authority.failure_reason())
                    except ValueError as failure:
                        self.stop(str(failure))
            elif message.get("epoch") != self.state.epoch or type(message.get("epoch")) is not int:
                raise ValueError(f"Expired motion epoch (received {message.get('epoch')!r}, current {self.state.epoch}); {self.state.reason}. Review and start a new plan")
            elif isinstance(kind,str) and kind.startswith("task_operator_"):
                await self.operator.handle(message)
            elif self.state.phase == 'operator_wheels' and kind not in ('pulse','task_capabilities'):
                raise ValueError('Select Arms before arm or task commands')
            elif isinstance(kind,str) and kind.startswith("task_preparation_"):
                await self.preparation.handle(message)
            elif self.state.phase == "positioning" and kind not in ("pulse",):
                raise ValueError("Stop and park positioning before arm, gripper, lift, navigation or task commands")
            elif self.preparation.active and ((kind in ("plan","navigation_hold") or (isinstance(kind,str) and kind.startswith("policy_"))) or (isinstance(kind,str) and kind.startswith("task_") and kind not in ("task_visualize_cancel","task_freeze","task_pause","task_capabilities"))):
                raise ValueError("Complete or cancel preparation before other arm/task operations")
            elif isinstance(kind,str) and kind.startswith("task_"):
                if kind=="task_begin":self.preparation.check_handoff(message)
                await self.tasks.handle(message)
                if kind=="task_begin" and self.preparation.stage=="complete":
                    self.preparation.stage="idle";self.preparation.message="Task started explicitly from the verified recorded ready pose"
            elif self.tasks.run is not None and kind not in ("pulse",):
                raise ValueError("Freeze the active task before manual control")
            elif self.policy_initialized and self.operator.mode!='arms' and kind in ("navigation_hold","exit_navigation","enable"):
                raise ValueError("Policy mode keeps the base parked; disconnect to change control modes")
            elif kind == 'navigation_hold':
                if self.state.phase != 'holding' or not self.backend.enabled or self.state.fault:
                    raise ValueError('Navigation requires enabled, stationary holding arms')
                if self.clock()-self.state.seen > .100 or self.interlock.stationary_error() is not None:
                    raise ValueError('Fresh arms and stationary base required for navigation hold')
                pose_id = str(uuid.UUID(message.get('pose_id', '')))
                if message.get('model_id') != self.backend.model.id:
                    raise ValueError('Navigation pose model mismatch')
                q = np.asarray(message.get('target'), dtype=float)
                self.backend.model.validate(q)
                if np.max(np.abs(q-np.asarray(self.state.measured))) > math.radians(2):
                    raise ValueError('Prepare and reach the taught navigation pose first')
                self.navigation_pose = pose_id
                self.target = np.asarray(self.state.measured).copy()
                self.state = replace(self.state, phase='navigation', plan=None,
                                     reason='Navigation hold: fixed arms; reviewed base steps only')
            elif kind == 'exit_navigation':
                if self.interlock.stationary_error() is not None:
                    raise ValueError('Stop and park the base before arm manipulation')
                self.stop('Arm manipulation restored; base stationary')
            elif kind == "enable":
                if self.state.phase != "readonly" or self.state.fault:
                    raise ValueError("Connect to fault-free read-only arms first")
                if self.clock()-self.state.seen > .100:
                    raise ValueError("Arm telemetry is stale")
                self.backend.model.validate_measured(np.asarray(self.state.measured))
                self.interlock.enter()
                self.state = replace(self.state, phase="enabling", reason="Waiting for parked base; enabling seven joints per arm")
                self.operation = asyncio.create_task(self.enable())
            elif kind == "policy_initialize":
                if self.state.phase not in ("readonly","holding","ready") or self.state.fault:
                    raise ValueError("Policy initialization requires stationary, fault-free arms")
                self.interlock.enter()
                self.stop("Initializing policy hold and grippers; jaws may calibrate/open")
                self.state=replace(self.state,phase="enabling")
                self.operation=asyncio.create_task(self.enable(policy=True))
            elif kind == "policy_observe":
                if self.state.phase not in ("holding","ready") or not self.policy_initialized:
                    raise ValueError("Explicitly initialize policy hold/grippers first")
                if self.interlock.stationary_error() is not None:
                    raise ValueError("Parked stationary base required")
                cameras = message.get("cameras")
                self.check_policy_cameras(cameras)
                await self.read_state()
                if self.clock()-self.state.seen>.1: raise ValueError("Stale arm state")
                self.state=replace(self.state,epoch=self.state.epoch+1,phase="holding",plan=None,reason="Policy observation captured; no movement")
                self.policy_observation={"id":str(uuid.uuid4()),"state":native(np.asarray(self.state.measured),self.backend.grippers).tolist(),
                    "seen":self.clock(),"generation":self.state.generation,"model_id":self.backend.model.id,"cameras":cameras}
                self.policy_delivery={"kind":"observation","observation":self.policy_observation}
            elif kind == "policy_review":
                obs=self.policy_observation
                if not obs or obs["id"]!=message.get("observation_id") or self.clock()-obs["seen"]>30:
                    raise ValueError("Policy observation expired; observe again")
                if self.state.phase!="holding" or self.state.fault: raise ValueError("Hold before policy review")
                self.check_policy_cameras(obs["cameras"], compare_sequence=False)
                actual=native(np.asarray(self.state.measured),self.backend.grippers)
                self.check_policy_pose(actual,obs["state"])
                action={"kind":"policy","observation_id":obs["id"],"state":obs["state"],"task":message.get("task"),
                        "workspace":message.get("workspace"),"actions":message.get("actions")}
                self.state=replace(self.state,epoch=self.state.epoch+1,phase="planning",plan=None,reason="Validating policy segment; no movement")
                self.operation=asyncio.create_task(self.make_plan(action,self.state.epoch))
            elif kind == "policy_previewed":
                plan=self.state.plan
                if not plan or not plan.get("policy") or self.state.phase!="ready" or plan["id"]!=message.get("plan_id") or plan["digest"]!=message.get("digest"):
                    raise ValueError("Simulator receipt does not match current policy plan")
                plan=dict(plan,previewed=True)
                self.state=replace(self.state,plan=plan,reason="Simulator reviewed; separate operator Start still required")
                self.policy_delivery={"kind":"previewed","id":plan["id"],"digest":plan["digest"]}
            elif kind == "plan":
                if self.state.phase not in ("holding", "ready") or not self.backend.enabled or self.state.fault:
                    raise ValueError("Enable arms and hold before planning")
                if self.clock()-self.state.seen > .100:
                    raise ValueError("Arm telemetry is stale")
                if self.policy_initialized and self.operator.mode!='arms':
                    raise ValueError("Leave the policy session by disconnecting before using ordinary arm plans")
                action = message.get("action")
                if not isinstance(action, dict):
                    raise ValueError("A typed action is required")
                if message.get('operator_direct') is True:
                    self.operator.require(message)
                    table=self.operator.environment(message)
                    base=self.interlock.read_snapshot('.base')
                    check_rows(self.backend.model,[self.state.measured],height_floor(message))
                    action=dict(action,operator_environment=bind_height(dict(token=self.operator.token,mode=message['table_mode'],base_generation=base['generation'],frame_epoch=base['frame_epoch'],workspace=table),message))
                    bind_height(action,message)
                    if table is not None:action['workspace']=table
                planner = message.get("planner", "sdk")
                extra_checks = message.get("extra_checks", True)
                if type(extra_checks) is not bool or (planner != "mathnet" and not extra_checks):
                    raise ValueError("Extra checks option applies only to FsIK and must be boolean")
                if planner not in ("sdk", "mathnet") or (planner == "mathnet" and action.get("kind") != "translate"):
                    raise ValueError("Choose a known planner; MathNet supports hand translations only")
                reason = ("MathNet IK planning and independent SDK collision checks; no movement"
                          if planner == "mathnet" else "Planning without moving; initial IK warmup may take several minutes")
                self.state = replace(self.state, phase="planning", plan=None, reason=reason)
                self.operation = asyncio.create_task(self.make_plan(action, self.state.epoch, planner, extra_checks))
            elif kind in ("start", "pulse"):
                age = message.get("age_ms")
                fresh = (type(age) in (float, int) and math.isfinite(age) and 0 <= age <= 100
                         and message.get("can_move") is True)
                if kind == "start":
                    plan = self.state.plan
                    if self.state.phase != "ready" or plan is None or message.get("plan_id") != plan["id"]:
                        raise ValueError("Start requires this session's reviewed plan")
                    if type(age) not in (float, int) or not math.isfinite(age) or not 0 <= age <= 100:
                        raise ValueError(f"Start rejected: UI snapshot age {age!r} ms; required 0 <= age <= 100 ms")
                    if message.get("can_move") is not True:
                        raise ValueError(f"Start rejected: UI movement authority not granted (snapshot age {age:.1f} ms); keep the app active and leave text entry")
                    arm_age = self.clock()-self.state.seen
                    if arm_age > .100:
                        raise ValueError(f"Start rejected: arm telemetry age {arm_age*1000:.1f} ms; required <= 100 ms")
                    base_error = self.interlock.stationary_error()
                    if base_error is not None:
                        raise ValueError("Start rejected: " + base_error)
                    if np.max(np.abs(np.asarray(self.state.measured)-plan["start"])) > math.radians(2):
                        raise ValueError("Arm moved since planning; plan again")
                    environment=plan.get('operator_environment')
                    if environment is not None:
                        self.operator.require(dict(operator_token=environment['token']))
                        require_binding(plan,environment)
                        check_rows(self.backend.model,[self.state.measured],height_floor(plan))
                        base=self.interlock.read_snapshot('.base')
                        if base['generation']!=environment['base_generation'] or base['frame_epoch']!=environment['frame_epoch'] or self.operator.environment(dict(table_mode=environment['mode'],workspace=environment['workspace']))!=environment['workspace']:
                            raise ValueError('Arm plan environment changed; plan again')
                    if plan.get("preparation_profile"):
                        raise ValueError("Use the explicitly reviewed preparation Start command")
                    if plan.get("policy"):
                        if not plan.get("previewed") or message.get("digest")!=plan["digest"] or message.get("scene_clear") is not True:
                            raise ValueError("Complete this simulator preview and confirm the live scene before Start")
                        obs=self.policy_observation
                        if not obs or obs["id"]!=plan["observation_id"] or self.clock()-obs["seen"]>30:
                            raise ValueError("Policy observation expired")
                        self.check_policy_cameras(obs["cameras"],compare_sequence=False)
                        self.check_policy_pose(native(np.asarray(self.state.measured),self.backend.grippers),plan["native_start"])
                        self.state=replace(self.state,plan=dict(plan,previewed=False))
                    if plan.get("rest_contact_threshold") is not None:
                        threshold=plan["rest_contact_threshold"]
                        if plan.get("policy") and hasattr(self.backend,"reset_config"):
                            threshold=min(threshold,self.backend.reset_config.reset_torque_threshold)
                        self.backend.begin_rest_guard(threshold)
                    if plan.get("native_reset"):
                        self.backend.begin_native_reset(plan, np.asarray(self.state.measured))
                    self.remote_authority.begin(message)
                    self.state = replace(self.state, phase="moving", started=self.clock(), last_authority=self.clock(), reset_tick_slot=-1, reset_finished=False, reason="Executing reviewed native SDK reset" if plan.get("native_reset") else "Executing reviewed plan")
                elif self.state.phase == "moving":
                    if not fresh:
                        self.stop("UI snapshot expired or window inactive; hold retained")
                    else:
                        if not self.remote_authority.required:self.state = replace(self.state, last_authority=self.clock())
            else:
                raise ValueError("Unsupported command")
        except Exception as failure:
            error = str(failure)
            if not accepted_session:
                pass
            elif message.get("kind") in ("task_visualize_observe", "task_visualize_predict", "task_visualize_cancel"):
                self.tasks.cancel_visualization()
                self.policy_delivery=dict(kind="task_visualization_failed",request_id=message.get("request_id"),reason=error)
            elif message.get("kind")=="task_predict" and self.tasks.run is not None and self.state.phase=="moving":
                self.tasks.pause(f"Replacement rejected: {error}",failed=True)
            elif (valid_session and message.get("kind")=="task_pulse"
                  and (self.tasks.run is None or message.get("run_id")!=self.tasks.run["id"])):
                # A local stop may have revoked the run in tick(), before this
                # in-flight heartbeat arrives. Preserve its failure delivery and
                # epoch instead of replacing the cause with another Stop. An old
                # run's heartbeat must not cancel a newly authorized run either.
                if (self.state.generation,message.get('run_id')) in self.tasks.completed_runs:
                    # Completion intentionally revokes the one-chunk run before
                    # its queued receipts reach the desktop. A pulse already in
                    # flight is a terminal no-op; it must not outrank those
                    # receipts with a false task_failed or restore authority.
                    error=None
                elif self.policy_delivery is None and not self.tasks.deliveries:
                    reason=("Task stopped: "+self.state.reason if self.tasks.run is None
                            and error=="Expired task authority" else error)
                    self.policy_delivery=dict(kind="task_failed",run_id=message.get("run_id"),reason=reason)
            else:
                failed_token=message.get('token') if message.get('kind')=='task_operator_prepare' else self.operator.token
                if self.state.fault is None:
                    self.stop(f"Command rejected: {error}")
                if str(message.get('kind','')).startswith('task_operator_'):
                    self.policy_delivery=dict(kind='task_operator',version=1,token=failed_token,stage='failed',reason=error,request_id=message.get('request_id'))
                elif message.get('kind') in ('task_begin','task_return','task_observe','task_predict'):
                    self.policy_delivery=dict(kind='task_failed',run_id=message.get('run_id'),reason=error)
        if not accepted_session:
            return {"version": 1, "kind": "ack", "sequence": sequence, "ok": False,
                    "error": error, "status": self.status(), "policy": None}
        payload = self.policy_delivery
        self.policy_delivery = None
        if payload is None:
            payload = self.tasks.delivery()
        if payload is None:
            payload = self.preparation.feedback()
        if payload is None:
            payload = self.tasks.feedback()
        plan=self.state.plan
        if plan and plan.get("policy") and self.state.phase=="ready" and plan["id"]!=self.policy_sent_plan:
            self.policy_sent_plan=plan["id"]
            payload={"kind":"plan","plan":{k:v for k,v in plan.items() if k!="path"}}
        renewed = False
        if error is None and isinstance(message.get("lease_renewal"), dict):
            outcome = self.remote_authority.control_renewal(message, self.state.generation, self.state.epoch)
            renewed = outcome in ("renewed", "superseded")
            if outcome == "renewed":
                self.state = replace(self.state, last_authority=self.clock())
        return {"version": 1, "kind": "ack", "sequence": sequence, "ok": error is None,
                "server_time":clock_lower_bound(self.clock),"renewed_control":renewed,
                "error": error, "status": self.status(), "policy":payload}

    def check_policy_cameras(self,cameras,compare_sequence=True, *, limits=None):
        from task_completion import cycle_limits
        max_age=(cycle_limits(self.tasks.run) if limits is None else limits)["capture_age_ms"]/1000.
        if not isinstance(cameras,list) or {c.get("slot") for c in cameras}!={"overhead","left_arm","right_arm"} or len(cameras)!=3:
            raise ValueError("Three physical cameras / four views required")
        times=[]
        for camera in cameras:
            health=self.interlock.read_snapshot(".camera-"+camera["slot"])
            if not health.get("live") or health.get("source_id")!=camera.get("source_id") or not 0<=self.clock()-health["seen"]<=max_age:
                raise ValueError("Policy camera stale or restarted")
            if compare_sequence:
                seen=next((x["seen"] for x in health["history"] if x["sequence"]==camera.get("sequence")),None)
                if seen is None or not 0<=self.clock()-seen<=max_age:
                    raise ValueError("Frozen policy camera frame expired")
                times.append(seen)
        if times and max(times)-min(times)>.25: raise ValueError("Camera skew exceeds 250 ms")

    def task_snapshot_times(self, cameras):
        """Separate local live-feed health from bounded frozen-image transfer."""
        from task_completion import cycle_limits
        limits=cycle_limits(self.tasks.run)
        self.check_policy_cameras(cameras, compare_sequence=False)
        times=[]
        bounds=[]
        for camera in cameras:
            if type(camera.get('sequence')) is not int or camera['sequence'] < 1:
                raise ValueError('Invalid native camera capture sequence')
            health=self.interlock.read_snapshot('.camera-'+camera['slot'])
            now=self.clock()
            if (not health.get('live') or health.get('source_id') != camera.get('source_id')
                or not 0 <= now-health['seen'] <= limits["capture_age_ms"]/1000.):
                raise ValueError('Policy camera stale or restarted')
            receipt=next((frame for frame in health.get('policy_history', [])
                          if frame['sequence']==camera['sequence']), None)
            if receipt is None:
                raise ValueError('Native camera capture receipt unavailable; recapture or reconnect')
            if 'stream_generation' in receipt:
                if (camera.get('stream_generation') != receipt['stream_generation']
                    or camera.get('frame_id') != receipt['frame_id']):
                    raise ValueError('Stream frame identity mismatch')
            seen,published=receipt['seen'],receipt['published']
            if not all(math.isfinite(value) for value in (seen,published)) or not 0 <= published-seen <= .5:
                raise ValueError('Native camera frame was stale before transfer')
            age=now-seen
            if not 0 <= now-published or not 0 <= age <= limits["transfer_ms"]/1000.:
                raise ValueError(f'Camera snapshot transfer expired ({age:.3f} s; limit {limits["transfer_ms"]/1000.:g} s); capture fresh views')
            latest=receipt.get('latest_seen',seen)
            if not math.isfinite(latest) or not seen<=latest<=published:
                raise ValueError('Invalid native camera exposure range')
            bounds.extend((seen,latest))
            times.append((seen+latest)/2)
        spread=max(bounds)-min(bounds)
        if spread > limits["camera_skew_ms"]/1000.:
            raise ValueError(f'Policy views are not synchronized within {limits["camera_skew_ms"]} ms ({spread*1000:.1f} ms)')
        return times

    @staticmethod
    def check_policy_pose(actual,expected):
        from task_completion import check_observed_pose
        check_observed_pose(actual, expected)

    async def release(self):
        self.stop("Controller disconnected; movement cannot resume")
        self.remote_authority.connected=False
        self.closed = True
        if self.operation is not None:
            # Let transactional enable finish holding; planning was cancelled.
            await asyncio.gather(self.operation, return_exceptions=True)
        if self.planner_warmup is not None and not self.planner_warmup.done():
            self.planner_warmup.cancel()
            await asyncio.gather(self.planner_warmup, return_exceptions=True)
        await self.planning_session.close()
        async with self.command_gate:
            await self.backend.close()
        if getattr(self.backend, "released_arm", None) is None:
            self.interlock.leave()  # only after SDK confirms bus/core teardown
        self.target = None
        self.state = State(epoch=self.state.epoch+1, reason="Disconnected; torque preserved")


async def serve(backend, interlock, port, token, stopped):
    from websockets.asyncio.server import serve as websocket_server
    from websockets.exceptions import ConnectionClosed
    from websockets.protocol import State as SocketState
    from remote_link import configured_timeout_ms
    controller = ArmController(backend, interlock, remote_authority_required=True,remote_timeout_ms=configured_timeout_ms())
    native = None
    if os.environ.get("AXOL_AUTHORITY_SOCKET"):
        from native_authority import NativeRemoteAuthority
        native = NativeRemoteAuthority(token, controller.remote_authority.timeout_ms)
        controller.remote_authority = native
    owner = None
    owner_released = asyncio.Event()
    owner_released.set()

    from app_motion_bridge import MAX_TASK_UPLOAD

    async def read_control(socket):
        raw = await socket.recv()
        if not isinstance(raw, str) or len(raw.encode('utf-8')) > 65536:
            raise ValueError("Bounded text JSON required")
        return raw

    async def peer(socket):
        nonlocal owner
        claimed = False
        try:
            if socket.request.path == "/authority":
                if native is not None:
                    raise ValueError('Use the negotiated Rust authority receiver')
                from arm_authority import serve_authority
                await serve_authority(socket,controller,token,lambda:owner is not None and owner.state==SocketState.OPEN,controller.tasks.diagnostic)
                return
            if socket.request.path == "/task-plan":
                await controller.tasks.serve_desktop(socket, token, lambda: owner is not None and owner.state==SocketState.OPEN)
                return
            if socket.request.path != "/arms":
                raise ValueError("Use /arms")
            hello = json.loads(await asyncio.wait_for(read_control(socket), 3))
            import hmac
            if hello.get("version") != 1 or hello.get("kind") not in ("hello", "release_torque", "release_single_arm", "restore_arm_pair") or not isinstance(hello.get("token"), str) or not hmac.compare_digest(hello["token"], token):
                raise ValueError("Invalid arm session token")
            if ("AXOL_JETSON_PREVIEW" in os.environ and os.environ.get("AXOL_JETSON_NAMED_EXECUTION") != "1"
                    and hello["kind"] != "hello"):
                await socket.send(json.dumps(dict(ok=False, error="Torque changes are unavailable in Jetson preview mode")))
                return
            if owner is not None and owner.state != SocketState.OPEN:
                await asyncio.wait_for(owner_released.wait(), 3)
            if owner is not None:
                raise ValueError("Another controller owns the arms")
            owner = socket
            owner_released.clear()
            if hello["kind"] != "hello":
                try:
                    if backend.simulation:
                        raise ValueError("Torque release is available only on hardware")
                    if controller.state.generation is not None:
                        raise ValueError("Arm teardown has not completed")
                    interlock.enter()
                    try:
                        reason = interlock.stationary_error()
                        if reason:
                            raise ValueError(reason)
                        if hello["kind"] == "release_single_arm":
                            side = hello.get("side")
                            if side not in ("left", "right"):
                                raise ValueError("Select the arm to release")
                            await backend.release_torque(side)
                        elif hello["kind"] == "restore_arm_pair":
                            await backend.release_torque("restore")
                        else:
                            await backend.release_torque()
                    finally:
                        if getattr(backend, "released_arm", None) is None:
                            interlock.leave()
                    result = dict(ok=True)
                except Exception as error:
                    result = dict(ok=False, error=str(error))
                finally:
                    owner = None
                    owner_released.set()
                await socket.send(json.dumps(result))
                return
            claimed = True
            await controller.claim()
            if native is not None:
                native.owner(controller.state.generation)
            await socket.send(json.dumps({"version": 1, "kind": "hello", "sequence": 0, "ok": controller.state.fault is None,
                                          "error": controller.state.fault, "status": controller.status(),
                                          "startup_inspection": getattr(backend, "startup_inspection", None) if controller.state.fault else None,
                                          "remote_authority":{"version":1,"budget_ms":controller.remote_authority.timeout_ms}}, allow_nan=False))
            async for raw in socket:
                if not isinstance(raw, str) or len(raw.encode('utf-8')) > 65536:
                    raise ValueError("Bounded text JSON required")
                message = json.loads(raw, parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
                if not isinstance(message, dict):
                    raise ValueError("Object required")
                await socket.send(json.dumps(await controller.handle(message), allow_nan=False))
        except ConnectionClosed:
            pass
        except (ValueError, asyncio.TimeoutError):
            await socket.close(1008, "Arm command/authentication rejected")
        finally:
            if claimed:
                try:
                    await controller.release()
                finally:
                    owner = None
                    owner_released.set()

    async def ticker():
        while not stopped.is_set():
            try:
                await controller.tick()
            except Exception as error:
                if controller.state.fault is None:
                    controller.state = replace(controller.state, fault=str(error))
                    controller.stop("Arm control fault; inspect SDK status")
            await asyncio.sleep(1/RATE)

    async def reader():
        while not stopped.is_set():
            try:
                await controller.read_state()
            except Exception as error:
                if controller.state.fault is None:
                    controller.state = replace(controller.state, fault=str(error))
                    controller.stop("Arm telemetry unavailable")
            await asyncio.sleep(.04)

    async with websocket_server(peer, "127.0.0.1", port, max_size=MAX_TASK_UPLOAD + (131076 if controller.quic_policy else 0), max_queue=1,
                                ping_interval=5, ping_timeout=5, close_timeout=1) as server:
        print(f"ARM_READY {server.sockets[0].getsockname()[1]}", flush=True)
        tasks = [asyncio.create_task(ticker()), asyncio.create_task(reader())]
        try:
            await stopped.wait()
            if owner is not None:
                await owner.close(1001, "Session ending")
                await asyncio.sleep(.1)
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            if native is not None:
                native.close()


async def main(args):
    if not args.simulate and not os.environ.get("AXOL_CONTROLLER_MANAGED_SESSION"):
        raise RuntimeError("Hardware mode requires the session supervisor")
    if not args.simulate:
        from almond_axol.utils.affinity import pin_realtime
        pin_realtime()
    token = "simulation" if args.simulate else os.environ["AXOL_CONTROLLER_ARM_TOKEN"]
    stopped = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stopped.set)
        except NotImplementedError:
            signal.signal(sig, lambda *_: loop.call_soon_threadsafe(stopped.set))
    await serve(SimulatedArms() if args.simulate else HardwareArms(), Interlock(), args.port, token, stopped)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8768)
    parser.add_argument("--simulate", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("Port must be between 1 and 65535")
    asyncio.run(main(args))
