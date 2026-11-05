"""Loopback, single-owner Jelly bridge. No SDK import in simulation mode."""
from __future__ import annotations

import argparse
from remote_link import DEFAULT_TIMEOUT_MS, validate_timeout_ms, configured_timeout_ms, outstanding_capacity
import asyncio
from dataclasses import dataclass, replace
from center_lift import CenterLift
import json
import logging
import math
import signal
import time
import uuid


NAVIGATION_INPUT_TIMEOUT = 0.150


@dataclass(frozen=True)
class Motion:
    forward: float = 0.0
    left: float = 0.0
    counterclockwise: float = 0.0


@dataclass(frozen=True)
class LiftStop:
    binding: dict
    epoch: int
    reason: str
    completed: bool
    start_percent: float | None
    jog_seen: bool
    summary: str

    def matches_sample(self, message):
        return (message.get('kind') == 'lift_sample'
                and type(message.get('epoch')) is int and message['epoch'] == self.epoch
                and all(message.get(k) == v for k, v in self.binding.items()))


class Simulator:
    simulation = True

    def __init__(self, enable_delay=0.0):
        self.enabled = False
        self.parked = False
        self.fault = None
        self.requested = Motion()
        self.enable_delay = enable_delay

    async def enable(self):
        await asyncio.sleep(self.enable_delay)
        self.enabled = True
        self.parked = True

    def command(self, motion):
        self.requested = motion
        self.parked = self.enabled and motion == Motion()

    async def disable(self):
        self.command(Motion())
        self.enabled = False
        self.parked = False


class Hardware:
    simulation = False

    def __init__(self):
        from almond_axol.robot import Jelly, JellyConfig
        from almond_axol.settings import shared_config

        config = shared_config(JellyConfig, "teleop", "jelly")
        required = ("command_timeout", "can_timeout_ms", "frequency")
        if not all(hasattr(config, field) for field in required):
            raise RuntimeError("Installed SDK lacks the required Jelly watchdog configuration")
        if not config.wheels or config.channel is None:
            raise RuntimeError("Wheels are disabled in existing robot settings")
        from pathlib import Path
        if not Path("/sys/class/net", config.channel).is_dir():
            raise RuntimeError(f"Configured wheel bus is absent: {config.channel}")
        if config.hold_kp <= 0:
            raise RuntimeError("Existing parking stiffness is zero; validate robot settings first")
        self.jelly = Jelly(replace(config, lift=False, max_speed=5.0, turn_scale=0.5,
                                   axis_snap_deg=0.0, imu=False, yaw_hold_gain=0.0,
                                   frequency=50.0, command_timeout=0.2, can_timeout_ms=200.0))
        self.enabled = False

    @property
    def parked(self):
        return self.jelly.parked

    @property
    def fault(self):
        faults = [name for name in ("wheel_fault", "park_failed", "send_failed")
                  if getattr(self.jelly, name)]
        return ", ".join(faults) or None

    async def enable(self):
        try:
            await self.jelly.enable()
            self.enabled = True
            self.command(Motion())
        except BaseException:
            await self.jelly.disable()
            raise

    def command(self, motion):
        self.jelly.set_command(motion.forward, motion.left, motion.counterclockwise, lift=0)

    async def disable(self):
        try:
            await self.jelly.disable()
        finally:
            self.enabled = False


class Controller:
    """Event-loop-owned state. Expiry/stop revokes the arm epoch permanently."""
    def __init__(self, driver, clock=time.monotonic, remote_timeout_ms=DEFAULT_TIMEOUT_MS):
        self.remote_timeout_ms=validate_timeout_ms(remote_timeout_ms)
        self.manual_input_timeout=self.remote_timeout_ms/1000.
        from arm_interlock import Interlock
        self.interlock = Interlock(clock=clock)
        self.driver = driver
        self.clock = clock
        self.generation = None
        self.sequence = 0
        self.epoch = 0
        self.frame_epoch = 0
        self.armed = False
        self.last_input = None
        self.input_deadline = None
        self.navigation = None
        self.positioning = None
        self.positioning_prepared = None
        self.operator_hold = None
        self.used_proposals = set()
        self.motion = Motion()
        self.column = CenterLift(driver.simulation)
        self.lift_binding = None
        self.lift_stop = None
        self.lift_neutral = False
        self.lift_jog_seen = self.lift_motion_seen = False
        self.lift_peak_velocity = 0
        self.lift_started = None
        self.lift_height = None
        self.lift_deadline = 0.
        self.lift_stopped_at = None
        self.last_percent = None
        self.lift_settling = False
        self.reason = "Waiting for a controller"
        self.fault = None

    @staticmethod
    def positioning_binding(message):
        binding={key:message.get(key) for key in ("token","arm_generation","arm_epoch","model_id","pose_digest","plan_id","carry_policy")}
        if binding["carry_policy"] != "forward_fold_v1": raise ValueError("Forward-fold positioning policy required")
        for key in ("token","arm_generation","plan_id"): binding[key]=str(uuid.UUID(binding[key] or ""))
        if type(binding["arm_epoch"]) is not int or any(not isinstance(binding[key],str) or len(binding[key])!=64 for key in ("model_id","pose_digest")):
            raise ValueError("Invalid positioning binding")
        return binding

    def claim(self):
        if self.generation is not None:
            return None
        self.stop("New connection; explicit arming required")
        self.generation = str(uuid.uuid4())
        self.sequence = 0
        self.lift_stop = None
        self.used_proposals.clear()
        return self.generation

    def release(self, generation):
        if self.generation == generation:
            self.stop("Controller disconnected")
            self.generation = None

    def stop(self, reason, *, lift_completed=False):
        if self.lift_binding is not None:
            sample = self.column.reading()
            elapsed = 0. if self.lift_started is None else self.clock() - self.lift_started
            start = f"{self.lift_height:.1f}%" if self.lift_height is not None else "unknown"
            end = f"{sample.height_percent:.1f}%" if sample and sample.height_percent is not None else "unknown"
            summary = (f"{reason} | commanded {elapsed:.2f} s at {self.column.jog_speed} counts/s"
                       f" | measured start {start}, at stop {end} | board jog {self.lift_jog_seen},"
                       f" moving {self.lift_motion_seen}, peak absolute velocity {self.lift_peak_velocity} counts/s"
                       f" | base epoch {self.epoch}")
            self.lift_stop = LiftStop(self.lift_binding, self.epoch, reason, self.lift_started is not None
                                      and lift_completed, self.lift_height, self.lift_jog_seen, summary)
        if self.lift_started is not None:
            self.column.stop()
            self.lift_stopped_at = self.clock()
            self.lift_settling = True
        self.lift_binding = self.lift_started = self.lift_height = None
        self.lift_neutral = False
        self.navigation = None
        self.positioning = None
        self.positioning_prepared = None
        self.operator_hold = None
        self.armed = False
        self.motion = Motion()
        self.last_input = None
        self.input_deadline = None
        self.epoch += 1
        self.reason = reason
        if self.driver.enabled:
            try:
                self.driver.command(Motion())
            except Exception as error:
                self.fault = f"Zero command failed: {error}"

    def lift_issue(self):
        if self.armed or self.motion != Motion() or not self.driver.enabled or not self.driver.parked:
            return "Lift requires acknowledged parked wheels"
        if self.fault or self.driver.fault:
            return "Base fault during lift"
        return (self.interlock.operator_hold_error(self.lift_binding, 'lift')
                or self.column.issue(self.column.reading()))

    def tick(self):
        sample = self.column.reading()
        if sample and sample.height_percent is not None:
            if self.last_percent is not None and sample.height_percent != self.last_percent:
                self.frame_epoch += 1
            self.last_percent = sample.height_percent
            if self.lift_settling and not sample.moving and self.clock()-self.lift_stopped_at>=.5:
                self.lift_settling = False
        if self.lift_binding is not None:
            now = self.clock()
            issue = self.lift_issue()
            if now >= self.lift_deadline and not issue:
                issue = 'Lift input expired; prepare again'
            if self.lift_started is not None and sample is not None:
                self.lift_jog_seen |= bool(sample.jog)
                self.lift_motion_seen |= bool(sample.moving)
                self.lift_peak_velocity = max(self.lift_peak_velocity, abs(getattr(sample, 'velocity', 0)))
            if self.lift_started is not None and not issue:
                status = sample
                if status is None:
                    issue = "Lift feedback stale"
                elif now - self.lift_last_tick > .050:
                    issue = "Lift control loop delayed"
                elif status.height_percent < self.lift_height - .2:
                    issue = "Unexpected downward lift movement"
                elif now - self.lift_started >= self.column.maximum_hold_seconds or status.height_percent >= self.lift_height + 2.:
                    self.stop("Bounded raise complete", lift_completed=True)
                elif self.column.fake:
                    self.column.fake.height_percent += max(0., now-self.lift_last_tick) * .008 * self.column.jog_speed
            self.lift_last_tick = now
            if issue:
                self.stop(issue)
        if self.navigation is not None and self.armed:
            issue = self.interlock.navigation_error(self.navigation)
            if issue:
                self.stop(issue)
            elif self.clock() >= self.navigation['deadline']:
                self.stop('Navigation step completed; new observation and review required')
        elif self.operator_hold is not None and self.armed:
            issue=self.interlock.operator_hold_error(self.operator_hold)
            if issue:self.stop(issue)
        elif self.positioning is not None and self.armed:
            issue = self.interlock.positioning_error(self.positioning)
            if issue: self.stop(issue)
        elif self.interlock.locked and self.armed:
            self.stop("Arm mode locks out wheel driving")
        fault = self.driver.fault
        if fault:
            self.fault = fault
            if self.armed:
                self.stop("Motor fault; intervention required")
        input_timeout = NAVIGATION_INPUT_TIMEOUT if self.navigation is not None else self.manual_input_timeout
        if self.armed and (self.last_input is None or self.clock() - self.last_input >= input_timeout
                           or (self.input_deadline is not None and self.clock() >= self.input_deadline)):
            self.stop("Input expired; explicit rearming required")
        if self.driver.enabled:
            if self.armed and self.motion != Motion():self.frame_epoch += 1
        self.driver.command(self.motion if self.armed else Motion())
        self.interlock.publish_base(self.status())

    def status(self):
        sample = self.column.reading()
        ended = self.lift_stop
        settled = (ended is not None and ended.completed and not self.lift_settling and
                   self.lift_binding is None and sample is not None and not sample.moving)
        return {"lift": {"version":1, "hold_seconds":self.column.maximum_hold_seconds, "percent": sample.height_percent if sample else None,
                         "issue": self.column.issue(sample), "moving": bool(sample and sample.moving),
                         "token": self.lift_binding['token'] if self.lift_binding else None, "settling":self.lift_settling, "neutral": self.lift_neutral, "idle_end": ended.binding['token'] if ended and not ended.completed else None,
                         "last_raise": ended.binding['token'] if settled else None,
                         "last_attempt": {"token": ended.binding["token"], "summary": ended.summary} if ended else None,
                         "start_percent": ended.start_percent if settled else None, "jog_seen": bool(settled and ended.jog_seen),
                         "commanded": self.lift_started is not None, "frame":self.frame_epoch},
                "generation": self.generation, "epoch": self.epoch, "armed": self.armed,
                "enabled": self.driver.enabled, "requested": self.motion.__dict__,
                "parked": self.driver.parked, "fault": self.fault or self.driver.fault,
                "simulation": self.driver.simulation, "reason": self.reason, "operator_modes_version": 1, "positioning_version": 1, "carry_policy": "forward_fold_v1", "frame_epoch": self.frame_epoch}

    def reply(self, kind, sequence, error=None):
        # Advertise a conservative clock lower bound. Windows Python 3.12 uses
        # coarse GetTickCount64; extrapolating its rounded tick without this
        # allowance could make a valid client deadline appear in the future.
        lower_bound = max(0., self.clock()-time.get_clock_info('monotonic').resolution)
        status=self.status()
        self.interlock.publish_base(status) # Publish the exact acknowledged parking/epoch before its reply.
        return {"version": 1, "kind": kind, "sequence": sequence, "ok": error is None,
                "error": error, "server_time": lower_bound, "remote_timeout_version":1,
                "remote_timeout_ms":self.remote_timeout_ms, "status": status}

    async def handle(self, message):
        sequence = message.get("sequence", 0) if isinstance(message, dict) else 0
        try:
            if not isinstance(message, dict) or type(message.get("version")) is not int or message.get("version") != 1:
                raise ValueError("Unsupported protocol")
            if self.generation is None or message.get("generation") != self.generation:
                raise ValueError("Wrong connection generation")
            if type(sequence) is not int or sequence <= self.sequence:
                raise ValueError("Stale or invalid sequence")
            self.sequence = sequence
            self.tick()  # Expire authority before processing a delayed renewal.
            kind = message.get("kind")
            # A jog may finish between sending a sample and receiving it. Return the
            # terminal receipt without renewing input, changing epochs or touching hardware.
            if self.lift_stop is not None and self.lift_stop.matches_sample(message):
                ended = self.lift_stop
                return self.reply("ack", sequence, None if ended.completed else ended.reason)
            if kind == "stop":
                self.stop("Stopped by operator")
            elif kind == "status":
                pass  # Status queries never renew a movement lease.
            elif type(message.get("epoch")) is not int or message.get("epoch") != self.epoch:
                raise ValueError("Expired arm epoch; explicitly rearm")
            elif self.lift_settling:
                raise ValueError('Waiting for measured lift stop')
            elif self.lift_binding is not None and kind != 'lift_sample':
                raise ValueError("Stop the lift session before another base command")
            elif kind == 'lift_prepare':
                if self.armed or self.motion != Motion() or self.fault or self.driver.fault:
                    raise ValueError("Stop wheels before preparing the lift")
                binding = {k:message[k] for k in ('token','arm_generation','arm_epoch','model_id','pose_digest')}
                if self.lift_stop is not None and self.lift_stop.binding['token'] == binding['token']:
                    raise ValueError("Prepare a new lift hold")
                issue = self.interlock.operator_hold_error(binding,'lift') or self.column.issue(self.column.reading())
                if issue: raise ValueError(issue)
                if not self.driver.enabled: await self.driver.enable()
                self.driver.command(Motion())
                parking_limit=asyncio.get_running_loop().time()+2.
                while not self.driver.parked:
                    issue=self.interlock.operator_hold_error(binding,'lift') or self.driver.fault
                    if issue or asyncio.get_running_loop().time()>=parking_limit:
                        raise ValueError(issue or "Wheel parking was not acknowledged")
                    if self.generation!=message['generation'] or self.epoch!=message['epoch']:
                        raise ValueError("Lift parking superseded")
                    await asyncio.sleep(.02)
                if self.generation != message['generation'] or self.epoch != message['epoch']:
                    raise ValueError('Lift preparation superseded while parking')
                self.lift_binding = binding
                self.lift_jog_seen = self.lift_motion_seen = False
                self.lift_peak_velocity = 0
                issue = self.lift_issue()
                if issue: raise ValueError(issue)
                self.lift_neutral = False
                self.lift_deadline = self.clock() + 8.
                self.reason = "Parked for column adjustment"
            elif kind == 'lift_sample':
                if not self.lift_binding or any(message.get(k)!=v for k,v in self.lift_binding.items()):
                    raise ValueError("Lift hold binding changed")
                now = self.clock()
                held, deadline = message.get('held'), message.get('input_deadline')
                if type(held) is not bool or type(deadline) not in (int,float) or not now < deadline <= now+self.manual_input_timeout:
                    raise ValueError("Lift input stale or invalid")
                if not held:
                    self.lift_deadline = deadline
                    self.lift_neutral = True
                    if self.lift_started is not None: self.stop("Lift released; check fresh depth", lift_completed=True)
                elif self.lift_neutral:
                    if self.lift_started is None:
                        sample = self.column.reading()
                        if sample is None or sample.moving: raise ValueError("Lift must start stationary")
                        self.lift_started = self.lift_last_tick = now
                        self.lift_height = sample.height_percent
                        self.frame_epoch += 1
                        self.column.raise_held()
                        self.reason = "Raising center column"
                    self.lift_deadline = deadline
            elif kind in ('operator_prepare','operator_arm'):
                if self.armed or self.fault or self.driver.fault:raise ValueError('Stop fault-free wheels before mode preparation')
                binding={key:message.get(key) for key in ('token','arm_generation','arm_epoch','model_id','pose_digest')}
                for key in ('token','arm_generation'):binding[key]=str(uuid.UUID(binding[key] or ''))
                if type(binding['arm_epoch']) is not int or any(not isinstance(binding[k],str) or len(binding[k])!=64 for k in ('model_id','pose_digest')):raise ValueError('Invalid operator hold binding')
                issue=self.interlock.operator_hold_error(binding)
                if issue:raise ValueError(issue)
                if kind=='operator_prepare':
                    if not self.driver.enabled:await self.driver.enable()
                    self.driver.command(Motion())
                    issue=self.interlock.operator_hold_error(binding)
                    if issue:raise ValueError(issue)
                    self.operator_hold=binding
                else:
                    if self.operator_hold!=binding or not self.driver.enabled or not self.driver.parked or message.get('neutral') is not True:raise ValueError('Fresh neutral operator wheel preparation required')
                    self.armed=True;self.motion=Motion();self.last_input=self.clock()
                self.reason='Wheels ready; Shift + direction to drive'
            elif kind == "positioning_prepare":
                if self.armed or self.navigation is not None or self.fault or self.driver.fault:
                    raise ValueError("Stop fault-free base before positioning preparation")
                binding = self.positioning_binding(message)
                issue = self.interlock.positioning_error(binding)
                if issue: raise ValueError(issue)
                if not self.driver.enabled: await self.driver.enable()
                self.driver.command(Motion())
                issue = self.interlock.positioning_error(binding)
                if issue: raise ValueError(issue)
                self.positioning_prepared = binding
                self.reason = "Positioning wheels prepared stationary; explicit neutral Arm required"
            elif kind == "positioning_arm":
                binding = self.positioning_binding(message)
                if self.armed or self.navigation is not None or self.fault or self.driver.fault or message.get("neutral") is not True:
                    raise ValueError("Positioning Arm requires fault-free disarmed base and released keys")
                if not self.driver.enabled or not self.driver.parked or self.positioning_prepared != binding:
                    raise ValueError("Prepare positioning wheels stationary first")
                issue = self.interlock.positioning_error(binding)
                if issue: raise ValueError(issue)
                self.positioning = binding
                self.positioning_deadman = False
                self.armed = True
                self.motion = Motion()
                self.last_input = self.clock()
                self.reason = "Positioning armed; Shift + drive keys at 25% manual demand"
            elif kind == 'navigation_prepare':
                if self.armed or self.fault or self.driver.fault:
                    raise ValueError('Stop fault-free base before navigation preparation')
                binding = {k: str(uuid.UUID(message.get(k, ''))) for k in ('arm_generation', 'pose_id')}
                binding['camera_source'] = self.interlock.read_snapshot('.camera-left_arm')['source_id']
                issue = self.interlock.navigation_error(binding)
                if issue:
                    raise ValueError(issue)
                if not self.driver.enabled:
                    await self.driver.enable()
                self.driver.command(Motion())
                issue = self.interlock.navigation_error(binding)
                if issue:
                    raise ValueError(issue)
                self.reason = 'Navigation wheels prepared stationary; observe, review and Start separately'
            elif kind == 'navigation_start':
                if self.armed or self.fault or self.driver.fault:
                    raise ValueError('Navigation step requires fault-free, stopped base')
                age = message.get('age_ms')
                if type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= 100 or message.get('can_move') is not True:
                    raise ValueError('Fresh active UI required for navigation Start')
                proposal = str(uuid.UUID(message.get('proposal_id', '')))
                if proposal in self.used_proposals or len(self.used_proposals) >= 4096:
                    raise ValueError('Navigation proposal consumed or session proposal budget exhausted')
                binding = {k: str(uuid.UUID(message.get(k, ''))) for k in ('arm_generation', 'pose_id', 'camera_source')}
                sequence_seen = message.get('camera_sequence')
                if type(sequence_seen) is not int or sequence_seen < 1:
                    raise ValueError('Exact reviewed camera observation required')
                issue = self.interlock.navigation_error(binding, sequence_seen)
                if issue:
                    raise ValueError(issue)
                action = message.get('action')
                motion = {'forward': Motion(.05, 0, 0), 'turn_left': Motion(0, 0, .05),
                          'turn_right': Motion(0, 0, -.05)}.get(action)
                if motion is None:
                    raise ValueError('Navigation supports only one bounded forward or yaw step')
                # Consume before await; canceled starts never become reusable.
                self.used_proposals.add(proposal)
                if not self.driver.enabled:
                    raise ValueError('Prepare navigation wheels stationary before reviewing a step')
                issue = self.interlock.navigation_error(binding, sequence_seen)
                if issue:
                    raise ValueError(issue)
                self.navigation = dict(binding, proposal_id=proposal, deadline=self.clock()+.5)
                self.armed = True
                self.motion = motion
                self.last_input = self.clock()
                self.reason = 'Executing reviewed navigation step; maximum 0.5 seconds'
            elif kind == 'navigation_finish':
                if self.navigation is not None:
                    if message.get('proposal_id') != self.navigation['proposal_id']:
                        raise ValueError('Navigation completion does not match active proposal')
                    self.stop('Navigation step completed; new observation and review required')
                # If a watchdog already stopped, retain its reason.
            elif kind == 'navigation_pulse':
                age = message.get('age_ms')
                if self.navigation is None or message.get('proposal_id') != self.navigation['proposal_id']:
                    raise ValueError('Expired navigation step; new review required')
                if type(age) not in (int, float) or not math.isfinite(age) or not 0 <= age <= 100 or message.get('can_move') is not True:
                    raise ValueError('Navigation UI heartbeat expired')
                self.last_input = self.clock()  # Never extend the step deadline.
            elif kind == "arm":
                if self.interlock.locked:
                    raise ValueError("Exit arm mode before arming wheels")
                if message.get("neutral") is not True:
                    raise ValueError("Release all keys before arming")
                if self.armed:
                    raise ValueError("Already armed")
                if self.fault or self.driver.fault:
                    raise ValueError("Motor fault requires intervention")
                if not self.driver.enabled:
                    await self.driver.enable()
                self.armed = True
                self.motion = Motion()
                self.last_input = self.clock()
                self.reason = "Armed; hold Shift to drive"
            elif kind in ("sample", "positioning_sample", "operator_sample"):
                if self.operator_hold is not None:
                    if kind!='operator_sample' or any(message.get(k)!=v for k,v in self.operator_hold.items()):raise ValueError('Operator wheel binding changed')
                    issue=self.interlock.operator_hold_error(self.operator_hold)
                    if issue:raise ValueError(issue)
                elif kind=='operator_sample':raise ValueError('Explicit operator wheel mode required')
                if self.positioning is not None:
                    if kind != "positioning_sample" or self.positioning_binding(message) != self.positioning:
                        raise ValueError("Ordinary samples cannot override positioning authority")
                    issue = self.interlock.positioning_error(self.positioning)
                    if issue: raise ValueError(issue)
                elif kind == "positioning_sample":
                    raise ValueError("Explicit positioning arming required")
                if self.navigation is not None:
                    raise ValueError('Keyboard samples cannot override a navigation step')
                deadline = message.get('input_deadline')
                if deadline is not None:
                    now = self.clock()
                    if type(deadline) not in (int, float) or not math.isfinite(deadline):
                        raise ValueError('Input deadline expired or invalid; explicitly rearm')
                    if not now < deadline <= now + self.manual_input_timeout:
                        raise ValueError(f'Input deadline expired or invalid; explicitly rearm ({(deadline-now)*1000:.1f} ms remaining)')
                values = [message.get(field) for field in ("forward", "left", "counterclockwise")]
                if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
                    raise ValueError("Motion must contain finite numbers")
                forward, left, yaw = values
                cap = .050001 if self.positioning is not None or self.operator_hold is not None else .200001
                if math.hypot(forward, left) > cap or abs(yaw) > cap:
                    raise ValueError("Motion exceeds session limits")
                if kind in ("positioning_sample","operator_sample") and deadline is None:
                    raise ValueError("Positioning input requires the absolute remote-link deadline")
                deadman = message.get("deadman")
                if type(deadman) is not bool or (not deadman and any(values)):
                    raise ValueError("Nonzero motion requires the deadman")
                if self.positioning is not None and getattr(self,"positioning_deadman",False) and not deadman:
                    self.stop("Positioning deadman released; explicitly rearm")
                if self.positioning is not None: self.positioning_deadman = deadman
                if self.armed:
                    self.motion = Motion(*values)
                    self.last_input = self.clock()
                    self.input_deadline = deadline
                elif any(values):
                    raise ValueError("Explicit arming required")
            else:
                raise ValueError("Unknown command")
            return self.reply("ack", sequence)
        except Exception as error:
            completed_pulse = (isinstance(message, dict) and message.get('kind') in ('navigation_pulse', 'navigation_finish')
                               and message.get('proposal_id') in self.used_proposals
                               and self.navigation is None and not self.armed
                               and self.reason.startswith('Navigation step completed'))
            if not completed_pulse:
                self.stop(f"Command rejected: {error}")
            # A delayed heartbeat is rejected, but cannot erase an already stopped completion.

            if not isinstance(error, ValueError):
                self.fault = str(error)
            return self.reply("ack", sequence if type(sequence) is int else 0, str(error))


async def serve_controller(controller, stop_event, port=8766, reply_delay=0.0):
    from websockets.asyncio.server import serve
    from websockets.exceptions import ConnectionClosed

    async def connection(socket):
        if socket.request.path != "/control":
            await socket.close(1008, "Use /control")
            return
        generation = controller.claim()
        if generation is None:
            await socket.close(1008, "Another controller owns this session")
            return
        tasks = []
        try:
            await socket.send(json.dumps(controller.reply("hello", 0), allow_nan=False))
            replies = asyncio.Queue(maxsize=outstanding_capacity(controller.remote_timeout_ms))

            async def receive_commands():
                async for raw in socket:
                    try:
                        if not isinstance(raw, str):
                            raise ValueError("Text JSON required")
                        message = json.loads(raw, parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
                    except ValueError as error:
                        controller.stop("Malformed command")
                        await socket.close(1008, str(error)[:100])
                        return
                    reply = await controller.handle(message)
                    delay = reply_delay(reply['sequence']) if callable(reply_delay) else reply_delay
                    await replies.put((asyncio.get_running_loop().time() + delay, reply))

            async def send_replies():
                while True:
                    due, reply = await replies.get()
                    await asyncio.sleep(max(0., due-asyncio.get_running_loop().time()))
                    await socket.send(json.dumps(reply, allow_nan=False))

            # A delayed acknowledgement must not stop receipt of fresh inputs.
            # Both queues are bounded; expired input deadlines cannot renew motion.
            tasks = [asyncio.create_task(receive_commands()), asyncio.create_task(send_replies())]
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for finished in done:
                await finished
        except ConnectionClosed:
            pass
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            controller.release(generation)

    async def ticker():
        while not stop_event.is_set():
            controller.tick()
            await asyncio.sleep(0.020)

    async with serve(connection, "127.0.0.1", port, max_size=4096, max_queue=1,
                     ping_interval=5, ping_timeout=5, close_timeout=1) as server:
        actual_port = server.sockets[0].getsockname()[1]
        print(f"READY ws://127.0.0.1:{actual_port}/control simulation={controller.driver.simulation}", flush=True)
        tick_task = asyncio.create_task(ticker())
        stop_task = asyncio.create_task(stop_event.wait())
        try:
            done, _ = await asyncio.wait((tick_task, stop_task), return_when=asyncio.FIRST_COMPLETED)
            if tick_task in done:
                await tick_task
        finally:
            controller.stop("Session ending")
            tick_task.cancel()
            stop_task.cancel()
            await asyncio.gather(tick_task, stop_task, return_exceptions=True)

async def main_async(args):
    if not args.simulate:
        import os
        if not os.environ.get("AXOL_CONTROLLER_MANAGED_SESSION"):
            raise RuntimeError("Hardware mode must be started through session.py run")
        # Match the installed SDK's control/camera core partition; never change host boot settings.
        try:
            from almond_axol.utils.affinity import pin_realtime
            pin_realtime()
        except ImportError:
            pass
    driver = Simulator(args.simulation_enable_delay) if args.simulate else Hardware()
    controller = Controller(driver,remote_timeout_ms=configured_timeout_ms())
    stopped = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stopped.set)
        except NotImplementedError:
            signal.signal(sig, lambda *_: loop.call_soon_threadsafe(stopped.set))
    try:
        def reply_delay(sequence):
            if args.simulation_reply_spike_every and sequence % args.simulation_reply_spike_every == 0:
                return args.simulation_reply_spike_delay
            return args.simulation_reply_delay
        await controller.column.open()
        await serve_controller(controller, stopped, args.port, reply_delay)
    finally:
        controller.stop("Adapter shutdown")
        try:
            await controller.column.close()
        finally:
            await driver.disable()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--simulate", action="store_true")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--simulation-reply-delay", type=float, default=0.0, help="Simulator-only response delay for transport tests")
    parser.add_argument("--simulation-enable-delay", type=float, default=0.0, help="Simulator-only arming delay for lifecycle tests")
    parser.add_argument("--simulation-reply-spike-every", type=int, default=0)
    parser.add_argument("--simulation-reply-spike-delay", type=float, default=0.0)
    arguments = parser.parse_args()
    if not 1 <= arguments.port <= 65535:
        parser.error("Port must be 1..65535")
    if any(not math.isfinite(value) or value < 0 for value in (arguments.simulation_reply_delay, arguments.simulation_enable_delay)):
        parser.error("Simulation delays must be finite and nonnegative")
    if arguments.simulation_reply_spike_every < 0 or not math.isfinite(arguments.simulation_reply_spike_delay) or arguments.simulation_reply_spike_delay < 0:
        parser.error("Simulation reply spikes must be finite and nonnegative")
    if not arguments.simulate and (arguments.simulation_reply_delay or arguments.simulation_enable_delay or arguments.simulation_reply_spike_every or arguments.simulation_reply_spike_delay):
        parser.error("Test delays are simulation-only")
    logging.basicConfig(level=logging.INFO)
    asyncio.run(main_async(arguments))
