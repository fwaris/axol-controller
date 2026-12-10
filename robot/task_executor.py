"""Task authority and single replacement slot, owned by the arm transport.

Inference stays on the workstation; trajectory validation stays in the existing
isolated planner process. Stop invalidates run identity and cancels planning.
"""
import os
import asyncio
from collections import deque
from dataclasses import replace
import hmac
import json
import math
from task_completion import cycle_limits, check_observed_pose, position_tolerance, configured_joint_degrees, VERSION as ENDPOINT_TOLERANCE_VERSION
import uuid
import numpy as np
from app_motion_bridge import solved_validator_revision
from native_actions import native, ARM_SLOTS, GRIP_SLOTS, task_workspace, TASK_EXECUTION_POLICY, JOINT_TARGET_POLICY, TASK_OBSERVATION_TIMEOUT, TASK_OBSERVATION_RESERVE
from task_trajectory import sample, braking_samples, STOP_TIME
from tip_height import arm_surface_lows, task_surface_lows, height_floor, bind_height, check_rows, require_binding, VERSION as SURFACE_VERSION, MARGIN as SURFACE_MARGIN, GEOMETRY_ID as SURFACE_GEOMETRY
from pose_history import at_exposure, PoseHistoryUnavailable
from sequential_cycle import (STRATEGY, strategy, describe, progress_outcome, progress_guards,
                              endpoint_hold, endpoint_response, endpoint_failure_summary, BUDGET_VERSION, MAX_SECONDS, MAX_TRAVEL, ENDPOINT_HOLD_VERSION, SETTLED_SECONDS, SETTLED_POSITION_MM, EndpointSettling, advance_settling)

def desktop_upload_budget(age):
    """Transfer only; never renews observation lifetime or movement authority."""
    if not math.isfinite(age) or age<0:
        raise ValueError('Invalid desktop observation age')
    seconds=min(20.,TASK_OBSERVATION_TIMEOUT-TASK_OBSERVATION_RESERVE-2.-age)
    if seconds<=0:
        raise ValueError('Desktop prediction needs a fresh observation')
    return seconds

def handoff_delay(planning_seconds):
    """Measured end-to-end work plus a scheduling reserve, not motion authority."""
    if not math.isfinite(planning_seconds) or planning_seconds<0:
        raise ValueError('Invalid measured planning latency')
    return max(.75,planning_seconds+max(.75,.15*planning_seconds))

def refill_estimate(samples, planning_seconds, inference_seconds):
    """Shadow timing only. Samples are completed successors of this task on the robot clock."""
    if len(samples) < 8:
        return handoff_delay(planning_seconds) + inference_seconds, "baseline"
    ordered = sorted(samples)
    return handoff_delay(ordered[math.ceil(.95 * len(ordered)) - 1]), "matched_p95"


def committed_samples(parent, started, exposure, handoff, fps=15, horizon=32):
    """Row zero has the capture timestamp in the versioned Cartesian policy contract."""
    if exposure < started or handoff <= exposure:
        return None
    elapsed = exposure - started
    times = [i / fps for i in range(horizon) if elapsed + i / fps <= parent["duration"]]
    committed = sum(exposure + t < handoff for t in times)
    if not 1 <= committed < len(times):
        return None
    return dict(parent_plan_id=parent["id"], capture_time_s=exposure, start_at=handoff,
                committed_steps=committed,
                samples=[sample(parent, elapsed + t)[0].tolist() for t in times])


class TaskExecutor:
    def __init__(self, owner):
        self.owner=owner
        self.endpoint_joint_tolerance=configured_joint_degrees()
        self.run=None
        self.pending=None
        self.latest_prediction=None
        self.active_observation=None
        self.pending_observation=None
        self.deliveries=deque()
        self.trace=deque(maxlen=256)
        self.trace_index=0
        self.validation_task=None
        self.desktop_offer=None
        self.observation=None
        self.review_started=None
        self.reviewed=False
        # Bounded capture-time history for native image transfers and previews.
        # This is not an execution feedback deadline; local guards stay unchanged.
        self.pose_history=deque(maxlen=2400)
        self.planning_latency=1.
        self.validation_latency=.35
        self.last_camera_check=0.
        self.braking=False
        self.visualization=None
        self.visualization_job=None
        self.cycle=None
        self.cycle_history=[]
        self.cycle_rejections=0
        # Bounded terminal identities let late task pulses drain completion
        # receipts without being mistaken for a new failure or renewing motion.
        self.completed_runs=deque(maxlen=32)

    def sequential(self):
        return bool(self.run and self.run.get('execution_strategy')==STRATEGY)

    def continuous(self):
        return bool(self.run and self.run.get('continuity_version')==1)

    def continuation_wait(self):
        c=self.owner
        if not self.continuous():return None
        if self.pending is not None:
            return 'Waiting for the committed handoff before capturing fresh views'
        if (c.state.phase=='moving' and
                c.clock()+handoff_delay(self.planning_latency)+STOP_TIME>=c.state.started+c.state.plan['duration']):
            return 'Finishing the validated stop; fresh views will be captured in hold'
        return None

    def diagnostic(self,kind,**values):
        if kind == "validated":
            for source, target in (("observation_to_accept_s", "observation_to_accept_ms"),
                                   ("worker_seconds", "worker_ms"), ("wire_decode_seconds", "wire_decode_ms")):
                if values.get(source) is not None:
                    values[target] = values[source] * 1000
        self.trace_index += 1
        values["trace_index"] = self.trace_index
        values.setdefault("run_id", (self.run or {}).get("id"))
        self.trace.append(dict(at=self.owner.clock(),kind=kind,**values))

    def event(self, kind, **values):
        value=dict(kind="task_"+kind,run_id=(self.run or {}).get("id"),**values)
        if self.sequential() and self.observation:
            value.setdefault('cycle_id',self.observation['id'])
            value.setdefault('observation_id',self.observation['id'])
            value.setdefault('at',self.owner.clock())
        if self.continuous() or self.sequential():
            if len(self.deliveries)>=32:raise ValueError('Continuous task event backlog exceeded')
            self.deliveries.append(value)
        else:self.owner.policy_delivery=value

    def delivery(self):
        return self.deliveries.popleft() if self.deliveries else None

    def cancel_visualization(self):
        self.visualization=None
        if self.visualization_job is not None and not self.visualization_job.done():
            self.visualization_job.cancel()
        self.visualization_job=None

    def clear_quic_offer(self):
        self.quic_offer=None
        guard=getattr(self,"quic_guard",None)
        if guard:guard.clear()

    def cancel(self):
        self.clear_quic_offer()
        self.cancel_visualization()
        self.run=None; self.pending=None; self.observation=None; self.review_started=None;self.reviewed=False
        self.braking=False
        self.latest_prediction=None;self.active_observation=None;self.pending_observation=None
        self.desktop_offer=None
        self.cycle=None;self.cycle_history=[];self.cycle_rejections=0
        self.deliveries.clear()
        operation=self.owner.operation
        try: current=asyncio.current_task()
        except RuntimeError: current=None
        if operation is not None and operation is not current and not operation.done() and self.owner.state.phase!="enabling":
            operation.cancel()

    def record(self):
        c=self.owner
        sample=(c.state.seen,native(np.asarray(c.state.measured),c.backend.grippers).copy())
        self.pose_history.append(sample)

    def check_task_pose(self, actual, expected):
        self.owner.check_policy_pose(actual, expected)
        limits = cycle_limits(self.run)
        if limits["start_joint_mdeg"] != 500 or limits["start_jaw_permille"] != 20:
            check_observed_pose(actual, expected, limits)

    def require_ready(self):
        c=self.owner
        if not c.backend.enabled or c.state.fault or c.clock()-c.state.seen>.1:
            raise ValueError("Enabled, fault-free arms with fresh feedback required")
        error=c.interlock.stationary_error()
        if error: raise ValueError(error)

    def check_identity(self,message):
        if not self.run or message.get("run_id")!=self.run["id"]:
            raise ValueError("Expired task authority")
        self.require_ready()
        if self.owner.clock()>self.run["deadline"]:
            raise ValueError("Task time limit reached")

    async def handle(self,message):
        c=self.owner;kind=message["kind"];now=c.clock()
        if kind in ("task_visualize_observe", "task_visualize_predict", "task_visualize_cancel"):
            await self.handle_visualization(message)
            return
        age=message.get("age_ms")
        fresh=type(age) in (int,float) and math.isfinite(age) and 0<=age<=100 and message.get("can_move") is True
        if kind=="task_pulse":
            self.check_identity(message)
            if c.remote_authority.required:
                # The dedicated heartbeat owns the movement deadline. The
                # task command cannot renew it or impose the legacy 100 ms rule.
                if c.remote_authority.expired(c.state.last_authority):
                    raise ValueError(c.remote_authority.failure_reason())
            else:
                if not fresh:
                    raise ValueError("Task application heartbeat expired")
                c.state=replace(c.state,last_authority=now)
            return
        if fresh and not c.remote_authority.required: c.state=replace(c.state,last_authority=now)
        if kind=="task_capabilities":
            self.event("capabilities",version=1,task_guard_limits_version=1,jetson_workstation_clearance_version=1,task_constraints_version=1,progress_guards_version=2,sequential_cycle_version=BUDGET_VERSION,sequential_max_seconds=MAX_SECONDS,sequential_max_travel_m=MAX_TRAVEL,endpoint_hold_version=ENDPOINT_HOLD_VERSION,endpoint_tolerance_version=ENDPOINT_TOLERANCE_VERSION,endpoint_joint_tolerance_degrees=self.endpoint_joint_tolerance,endpoint_position_tolerance_mm=SETTLED_POSITION_MM,solved_joint_version=1,cartesian_execution_version=1,cartesian_continuity_version=1,continuous=True,return_to_start=True,model_led_workspace=True,operator_modes_version=1,surface_recovery_version=1,named_pose_preview_only="AXOL_JETSON_PREVIEW" in os.environ and os.environ.get("AXOL_JETSON_NAMED_EXECUTION") != "1",named_pose_backend="AXOL_JETSON_PREVIEW" in os.environ,elbow_splay_version=1,pose_retraction_version=1,splayed_table_ready_version=1,pose_scene_override_version=2,pose_depth_version=1,stereo_review_version=1,bounded_task_prefix_version=1,observation_budget_version=1,joint_target_policy=JOINT_TARGET_POLICY,continuity_version=1,tip_height_version=SURFACE_VERSION,gripper_surface_margin=SURFACE_MARGIN,gripper_surface_geometry=SURFACE_GEOMETRY)
            return
        if kind in ("task_begin","task_return"):
            self.require_ready()
            if message.get("source_epoch") != c.state.epoch: raise ValueError("Task start was superseded by Freeze")
            if kind=="task_begin" and not c.policy_initialized:
                raise ValueError("Initialize policy and grippers explicitly before tasks")
            if c.state.phase not in ("holding","ready"):
                raise ValueError("Freeze and wait for holding before starting a task")
            intent=message.get('execution_intent') or None
            guards=progress_guards(message.get("progress_guards"))
            requested_constraints = message.get("task_constraints_version")
            if requested_constraints is not None and (type(requested_constraints) is not int or requested_constraints != 1
                    or message.get("desktop_plan_version") != 1):
                raise ValueError("Unsupported workstation task constraint contract; update and reconnect")
            sequential=strategy(message)
            if sequential and (message.get('desktop_plan_version')!=1 or intent not in ('one_chunk','continuous')):
                raise ValueError('Sequential cycles require explicit desktop execution intent')
            if sequential and (type(message.get('sequential_cycle_version')) is not int
                               or message['sequential_cycle_version']!=BUDGET_VERSION):
                raise ValueError('Matching sequential movement budget required; update the desktop app')
            if sequential and (type(message.get('endpoint_hold_version')) is not int
                               or message['endpoint_hold_version']!=ENDPOINT_HOLD_VERSION):
                raise ValueError('Matching bounded endpoint hold support required; update the desktop app')
            if sequential and (type(message.get('endpoint_tolerance_version')) is not int
                    or message['endpoint_tolerance_version'] not in (ENDPOINT_TOLERANCE_VERSION, 3, 4)
                    or type(message.get('endpoint_joint_tolerance_degrees')) not in (int,float)
                    or abs(message['endpoint_joint_tolerance_degrees']-self.endpoint_joint_tolerance)>1e-9
                    or not math.isfinite(message['endpoint_joint_tolerance_degrees'])):
                raise ValueError('Maximum endpoint angular error does not match this session; reconnect matching app and adapter')
            if sequential and message["endpoint_tolerance_version"] == 4 and not isinstance(message.get("task_guard_limits"),dict):
                raise ValueError("Missing requested cycle guard thresholds")
            guards_selected = cycle_limits(message)
            if sequential and guards_selected != cycle_limits(None) and message["endpoint_tolerance_version"] != 4:
                raise ValueError("Matching bounded cycle guard support is required")
            endpoint_mm = position_tolerance(message) if sequential else SETTLED_POSITION_MM
            if sequential and ((message['endpoint_tolerance_version'] == 3 and 'endpoint_position_tolerance_mm' not in message)
                    or (message['endpoint_tolerance_version'] == ENDPOINT_TOLERANCE_VERSION and endpoint_mm != SETTLED_POSITION_MM)):
                raise ValueError('Update and reconnect the adapter for selectable cycle endpoint position tolerance')
            continuity=message.get('continuity_version')
            if continuity is not None and (type(continuity) is not int or continuity!=1 or intent!='continuous'):
                raise ValueError('Matching explicit continuous stitching support required')
            if intent is not None:
                if intent not in ('one_chunk','continuous') or kind!='task_begin':raise ValueError('Unsupported operator execution intent')
                c.operator.require(message)
                if message.get('joint_target_policy')!=JOINT_TARGET_POLICY:
                    raise ValueError('Matching 10% joint projection support required; reconnect the updated app')
                if message.get('task_execution_policy')!=TASK_EXECUTION_POLICY:
                    raise ValueError('Matching bounded task prefix support required; reconnect the updated app')
                table=c.operator.environment(message)
                table_mode=message['table_mode']
            else:table_mode,table=task_workspace(message,kind)
            desktop=message.get('desktop_plan_version')
            if desktop is not None and (type(desktop) is not int or desktop!=1 or intent is None):
                raise ValueError('Matching desktop task planning support required')
            solved=message.get('solved_joint_version')
            if message.get('jetson_cartesian_version') is not None:
                raise ValueError('Raw Jetson task targets require workstation clearance')
            if 'AXOL_JETSON_PREVIEW' in os.environ and (
                    os.environ.get('AXOL_JETSON_NAMED_EXECUTION')!='1' or solved!=1 or desktop!=1
                    or intent!='continuous' or message.get('preview_first') is True or continuity!=1
                    or message.get('cartesian_continuity_version')!=1 or height_floor(message) is None):
                raise ValueError('Jetson tasks require workstation clearance, Cartesian continuity and a bound table height')
            if solved is not None:
                if type(solved) is not int or solved!=1 or desktop!=1 or message.get('cartesian_execution_version')!=1:
                    raise ValueError('Reconnect with matching workstation solved-joint support')
                from jetson_cartesian import validate_limits
                validate_limits(message.get('solved_joint_limits'))
                if 'AXOL_JETSON_PREVIEW' in os.environ:
                    session_limits=json.loads(os.environ['AXOL_JETSON_PREVIEW'])
                    if any(message['solved_joint_limits'][k]>session_limits[k] for k in ('velocity','acceleration','tip','elbow')):
                        raise ValueError('Workstation trajectory limits exceed the configured Jetson session limits')
            cartesian=message.get('cartesian_execution_version')
            observation_retry=message.get('observation_retry_version')
            if observation_retry is not None and (type(observation_retry) is not int or observation_retry!=1):
                raise ValueError('Unsupported observation retry version')
            if cartesian is not None:
                from cartesian_preview import execution_mode
                execution_mode(message)
                if desktop!=1 or intent not in ('one_chunk','continuous'):
                    raise ValueError('Cartesian execution requires a matching explicit desktop task')
            elif message.get('cartesian_continuity_version') is not None:
                raise ValueError('Unexpected Cartesian continuity support')
            floor=height_floor(message)
            if solved==1 and floor is None: raise ValueError("Set the table height before starting a workstation joint task")
            check_rows(c.backend.model,[c.state.measured],floor,surfaces=arm_surface_lows if solved==1 else task_surface_lows)
            run_id=str(uuid.UUID(message["run_id"]))
            limit=message.get("max_seconds",120)
            if type(limit) not in (float,int) or not math.isfinite(limit) or not 1<=limit<=600:
                raise ValueError("Task time limit must be 1–600 seconds")
            mode=message.get("mode","reviewed")
            if mode not in ("reviewed","continuous"): raise ValueError("Unsupported task mode")
            if intent is not None and (intent=='continuous')!=(mode=='continuous'):
                raise ValueError('Task mode does not match its explicit execution intent')
            if kind=="task_return" and (message.get("model_id")!=c.backend.model.id
                or message.get("simulation") is not c.backend.simulation):
                raise ValueError("Saved start pose identity mismatch")
            if not fresh: raise ValueError("Explicit task start requires fresh application authority")
            c.stop("New explicit task authority; previous motion discarded")
            if intent is not None:
                c.operator.token=message['operator_token'];c.operator.mode='arms'
            c.remote_authority.begin(message)
            c.state=replace(c.state,last_authority=now)
            self.run=dict(task_guard_limits=dict(guards_selected),endpoint_position_tolerance_mm=endpoint_mm,progress_guards=guards,id=run_id,deadline=now+limit,observation_after=now,observation_retry_version=observation_retry,mode=mode,table_mode=table_mode,workspace=table,execution_intent=intent,operator_token=message.get("operator_token"),
                          task=message.get("task","Return to saved start"),returning=kind=="task_return",preview_first=message.get("preview_first") is True,
                          solved_joint_version=solved,solved_joint_limits=message.get("solved_joint_limits"),execution_strategy=STRATEGY if sequential else None,continuity_version=continuity,desktop_plan_version=desktop,cartesian_execution_version=cartesian,
                          cartesian_continuity_version=message.get('cartesian_continuity_version'))
            bind_height(self.run,message)
            if kind=="task_return":
                action=dict(kind="task_return",run_id=run_id,state=native(np.asarray(c.state.measured),c.backend.grippers).tolist(),
                            target=message["target"],workspace=table)
                bind_height(action,self.run)
                c.state=replace(c.state,phase="planning",reason="Planning return to saved start")
                c.operation=asyncio.create_task(self.plan(action))
                self.event("begun")
            elif desktop == 1:
                self.run["task_constraints"] = self.effective_constraints(self.run)
                self.event("begun", progress_guards=guards, task_constraints=self.run["task_constraints"])
            else: self.event("begun",progress_guards=guards)
            return
        self.check_identity(message)
        if kind=="task_observe":
            if self.run.get('desktop_plan_version')==1 and c.desktop_profile is None:
                error=c.desktop_warmup_error
                if error:
                    raise ValueError('Desktop planner warmup failed: '+error)
                if self.run.get('observation_retry_version')!=1:
                    raise ValueError('Desktop planner is warming; acquire fresh views when ready')
                # Do not send an observation to inference until its downstream
                # validator is ready. Reuse the negotiated, authority-neutral
                # retry path and obtain a NEW capture once warmup completes.
                self.observation=None
                self.event('observation_retry',version=1,code='planner_warming',
                    reason='Preparing trajectory validation; waiting for fresh observations')
                return
            wait=self.continuation_wait()
            if wait and self.run.get('observation_retry_version')==1:
                self.observation=None
                self.event('observation_retry',version=1,code='continuation_window',reason=wait)
                return
            if self.braking: raise ValueError("Wait for controlled hold")
            if self.run.get('execution_intent') and not self.continuous() and c.state.phase=='moving':
                raise ValueError('Wait for task hold before capturing fresh observations')
            if self.sequential() and (self.cycle is not None or c.state.phase not in ('holding','ready')):
                raise ValueError('Wait for verified hold before capturing the next cycle')
            cameras=message["cameras"]
            await c.read_state()
            times=c.task_snapshot_times(cameras)
            sources={camera["slot"]:camera["source_id"] for camera in cameras}
            previous=self.run.get("camera_sources")
            if previous is not None and previous!=sources: raise ValueError("Camera source changed during the run")
            self.run["camera_sources"]=sources
            earliest=min(times)
            # Subtract the common clock offset before averaging. Identical
            # exposures must not round a fraction beyond the current clock.
            seen=earliest+math.fsum(time-earliest for time in times)/len(times)
            skew_limit=cycle_limits(self.run)["camera_skew_ms"]
            if max(times)-min(times)>skew_limit/1000.: raise ValueError(f"Policy views are not synchronized within {skew_limit} ms")
            try:
                if self.run.get('observation_retry_version')==1 and seen<self.run['observation_after']:
                    raise PoseHistoryUnavailable('Waiting for a camera frame captured after task preparation',
                        'before_task_start',before_start_ms=(self.run['observation_after']-seen)*1000)
                settings=cycle_limits(self.run)
                state=at_exposure(list(self.pose_history),seen,settings["pose_gap_ms"]/1000.,settings["pose_offset_ms"]/1000.)
            except PoseHistoryUnavailable as error:
                self.diagnostic('observation_pose_unavailable',code=error.code,
                    capture_age_ms=(c.clock()-seen)*1000,**error.timing)
                if self.run.get('observation_retry_version')!=1:
                    raise
                self.observation=None
                self.event('observation_retry',version=1,code=error.code,reason=str(error),
                    capture_age_ms=(c.clock()-seen)*1000,**error.timing)
                return
            self.observation=dict(id=str(uuid.uuid4()),seen=seen,state=state.tolist(),cameras=cameras,
                generation=c.state.generation,model_id=c.backend.model.id,
                transfer_age_ms=(c.clock()-min(times))*1000)
            if self.sequential():
                self.observation['execution_strategy']=STRATEGY
            if self.run.get("solved_joint_version")==1:
                parent=c.state.plan if c.state.phase=="moving" else None
                if parent is not None and seen<c.state.started:
                    self.event("observation_retry",version=1,code="parent_changed",reason="Capture preceded the active trajectory")
                    self.observation=None
                    return
                self.observation["parent_plan_id"]=parent["id"] if parent else None
            if self.run.get("desktop_plan_version")==1:
                self.observation["desktop_plan_version"]=1
            if self.run.get('cartesian_execution_version')==1:
                self.observation.update(cartesian_execution_version=1,execution_intent=self.run['execution_intent'])
                if self.continuous():
                    self.observation.update(continuity_version=1,cartesian_continuity_version=self.run['cartesian_continuity_version'])
            if self.continuous() and self.run.get("solved_joint_version")==1 and self.observation.get("parent_plan_id"):
                parent = c.state.plan
                now_capture = c.clock()
                inference = self.run.get("quic_inference_seconds", 0.)
                lead = handoff_delay(self.planning_latency) + inference
                latest = c.state.started + parent["duration"] - STOP_TIME
                estimate, estimator = refill_estimate(self.run.get("matched_successors", ()), self.planning_latency, inference)
                # Bind the same splice to the later transport exchange.
                ref = None
                if now + lead < latest and (getattr(c,"quic_policy",False) or inference > 0.):
                    ref = committed_samples(parent, c.state.started, seen, now + lead)
                if ref is not None:
                    self.observation["run_id"] = self.run["id"]
                    ref.update(observation_id=self.observation["id"], generation=self.observation["generation"],run_id=self.run["id"])
                    self.observation["committed_reference"] = ref
                self.diagnostic("successor_capture", observation_id=self.observation["id"], parent_plan_id=parent["id"],
                                exposure_at=seen, latest_handoff_at=latest, baseline_lead_s=lead,
                                shadow_lead_s=estimate, shadow_estimator=estimator, shadow_request_at=latest-estimate,
                                actual_request_at=now_capture, rtc_rows=len(ref["samples"]) if ref else 0)
            if getattr(c,"quic_policy",False) and self.run.get("desktop_plan_version")==1:
                import copy
                template, parent = self.desktop_template(self.observation, now-seen, now,self.run.get("quic_inference_seconds",0.))
                profile = c.desktop_profile
                context = dict(version=1,request=template,epoch=c.state.epoch,run_id=self.run['id'],
                    profile_id=profile['profile_id'],planning_latency=self.planning_latency,
                    planning_budget_seconds=desktop_upload_budget(now-seen))
                if self.run.get('quic_cached_profile')!=profile['profile_id']:
                    context['profile']=profile
                from quic_policy_guard import PolicyGate
                if getattr(self,"quic_guard",None) is None:self.quic_guard=PolicyGate()
                deadline=seen + cycle_limits(self.run)["age_s"]-TASK_OBSERVATION_RESERVE-2.
                if parent is not None:deadline=min(deadline,template['action']['splice']['start_at'])
                if deadline > now:
                    context["planning_budget_seconds"] = min(context["planning_budget_seconds"], deadline-now)
                key=self.quic_guard.offer((self.observation['id'],self.observation['generation'],self.observation['model_id'],
                    context['run_id'],context['epoch'],context['profile_id']),now,deadline)
                self.quic_offer=(self.observation,self.run,c.state.epoch,parent,copy.deepcopy(context),key)
                self.observation['planning_context']=context
            self.diagnostic("observation",observation_id=self.observation["id"],age_ms=(now-seen)*1000)
            self.event("observation",observation=self.observation)
        elif kind=="task_predict":
            if self.run.get("desktop_plan_version")==1:
                raise ValueError("This task requires direct desktop trajectory submission")
            obs=self.observation
            if not obs or obs.get("consumed") or message.get("observation_id")!=obs["id"] or now-obs["seen"]>cycle_limits(self.run)["age_s"]:
                raise ValueError("Expired or superseded task observation")
            c.check_policy_cameras(obs["cameras"],compare_sequence=False)
            if c.operation is not None and not c.operation.done() and not self.continuous():
                raise ValueError("Only one task validation may be in flight")
            action=dict(kind="task_policy",task_guard_limits=dict(cycle_limits(self.run)),run_id=self.run["id"],state=obs["state"],actions=message["actions"],
                        observation_id=obs["id"],workspace=self.run["workspace"],table_mode=self.run["table_mode"],supervised=True,latency_budget=message["latency_budget"]+self.planning_latency)
            bind_height(action,self.run)
            if self.run.get('execution_intent'):
                action['latency_budget']=min(12.,action['latency_budget'])
                action.pop('supervised',None)
                action.update(operator_direct=True,operator_token=self.run['operator_token'],task_execution_policy=TASK_EXECUTION_POLICY,joint_target_policy=JOINT_TARGET_POLICY)
                if self.continuous():
                    action['continuity_version']=1
                    self.latest_prediction=(action,obs)
                    obs['consumed']=True
                    self.diagnostic('prediction_received',observation_id=obs['id'],inference_seconds=message.get('inference_seconds'),observation_age_ms=(now-obs['seen'])*1000)
                    self.event('prediction_received',observation_id=obs['id'])
                    self.schedule_continuous()
                    return
                if c.state.phase=='moving':raise ValueError('Wait for task hold before capturing the next prediction')
            if c.state.phase=="moving":
                if self.run["mode"]!="continuous" or self.pending:
                    raise ValueError("Only one continuous replacement is allowed")
                plan=c.state.plan
                handoff=now+handoff_delay(self.planning_latency)
                if handoff+STOP_TIME>=c.state.started+plan["duration"]:
                    raise ValueError("Insufficient validated motion remains for replacement")
                q,v,a=sample(plan,handoff-c.state.started)
                action["splice"]=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=handoff,
                    elapsed=handoff-obs["seen"],blend=max(1.,self.planning_latency))
            else:
                self.check_task_pose(native(np.asarray(c.state.measured),c.backend.grippers),obs["state"])
                c.state=replace(c.state,phase="planning",reason="Validating next inference")
            obs["consumed"]=True
            c.operation=asyncio.create_task(self.plan(action))
        elif kind=="task_preview_begin":
            self.match_plan(message)
            self.review_started=now;self.reviewed=False
        elif kind=="task_preview_complete":
            plan=self.match_plan(message)
            if self.review_started is None or now-self.review_started<plan["duration"]:
                raise ValueError("Play the entire current trajectory first")
            self.reviewed=True;self.event("reviewed",plan_id=plan["id"])
        elif kind=="task_execute":
            plan=self.match_plan(message)
            if not self.reviewed: raise ValueError("Current simulator playback must finish before execution")
            c.remote_authority.begin(message)
            self.start(plan,message)
            self.event("started",plan_id=plan["id"])
        elif kind=="task_pause":
            self.pause("Paused; fresh observation required to resume")
        else: raise ValueError("Unsupported task command")

    def require_visualization(self):
        c=self.owner
        if self.run is not None or c.state.phase not in ("readonly", "holding", "ready"):
            raise ValueError("Visualization requires stationary arms with no active task")
        if c.state.fault or c.clock()-c.state.seen>.1:
            raise ValueError("Fresh, fault-free measured arms required for visualization")
        error=c.interlock.stationary_error()
        if error: raise ValueError(error)
        if c.operation is not None and not c.operation.done():
            raise ValueError("Wait for the current arm operation before visualization")

    async def handle_visualization(self,message):
        c=self.owner;kind=message["kind"]
        if kind=="task_visualize_cancel":
            self.cancel_visualization()
            return
        self.require_visualization()
        request_id=str(uuid.UUID(message["request_id"]))
        if kind=="task_visualize_observe":
            if self.visualization_job is not None:
                self.visualization_job.cancel()
            cameras=message["cameras"]
            # Latest camera health/source must remain live. Only display
            # snapshots may use older, exactly identified transferred frames.
            settings=cycle_limits(message)
            c.check_policy_cameras(cameras,compare_sequence=False, limits=settings)
            await c.read_state()
            times=[]
            for camera in cameras:
                health=c.interlock.read_snapshot(".camera-"+camera["slot"])
                captured=next((x["seen"] for x in health["history"] if x["sequence"]==camera["sequence"]),None)
                if captured is None or not 0<=c.clock()-captured<=settings["transfer_ms"]/1000.:
                    raise ValueError("Visualization snapshot transfer expired; request a new preview")
                times.append(captured)
            seen=sum(times)/len(times)
            if max(times)-min(times)>settings["camera_skew_ms"]/1000.:
                raise ValueError(f"Visualization views are not synchronized within {settings['camera_skew_ms']} ms")
            state=at_exposure(list(self.pose_history),seen,settings["pose_gap_ms"]/1000.,settings["pose_offset_ms"]/1000.)
            obs=dict(id=str(uuid.uuid4()),seen=seen,state=state.tolist(),cameras=cameras,
                     generation=c.state.generation,model_id=c.backend.model.id,cartesian_preview_version=1)
            strategy=message.get('preview_strategy','streaming')
            if strategy not in ('streaming',STRATEGY): raise ValueError('Unknown preview strategy')
            obs['preview_strategy']=strategy
            if message.get("solved_joint_version")==1 and c.desktop_profile:
                from jetson_cartesian import validate_limits
                validate_limits(message.get("solved_joint_limits"))
                obs.update(age_seconds=c.clock()-seen,solved_joint_version=1,solved_validator_revision=solved_validator_revision(),profile_id=c.desktop_profile["profile_id"],solved_preview_profile=c.desktop_profile,
                           solved_joint_limits=message["solved_joint_limits"])
            bind_height(obs,message)
            # Preview is read-only, but measured geometry must still belong to
            # this parked base frame. Legacy previews have no table model.
            environment=dict(message,table_mode=message.get('table_mode','model_led'))
            obs['table_mode']=environment['table_mode']
            obs['workspace']=c.operator.environment(environment)
            if obs.get("solved_joint_version") == 1:
                obs["task_guard_limits"] = dict(cycle_limits(message))
                obs["endpoint_position_tolerance_mm"] = position_tolerance(message)
                obs["task_constraints"] = self.effective_constraints(dict(obs, id=request_id,
                    execution_strategy=STRATEGY if strategy == STRATEGY else None))
            self.visualization=dict(request_id=request_id,epoch=c.state.epoch,observation=obs,
                                    grippers_measured=c.backend.simulation or c.policy_initialized)
            c.policy_delivery=dict(kind="task_visualization_observation",request_id=request_id,observation=obs)
        else:
            current=self.visualization
            if (not current or current["request_id"]!=request_id or current["epoch"]!=c.state.epoch
                or current.get("consumed") or message.get("observation_id")!=current["observation"]["id"]
                or c.clock()-current["observation"]["seen"]>30):
                raise ValueError("Expired or superseded visualization observation")
            c.check_policy_cameras(current["observation"]["cameras"],compare_sequence=False)
            cartesian=message.get('cartesian')
            if cartesian is not None:
                from cartesian_preview import bind
                bind(cartesian,current['observation'],c.backend.model)
                if message.get('actions') != cartesian['actions']:
                    raise ValueError('Cartesian preview values changed')
            current["consumed"]=True
            self.visualization_job=asyncio.create_task(self.render_visualization(current,message.get("actions"),cartesian,message.get("solved_chunk")))

    async def render_visualization(self,current,actions,cartesian=None,solved=None):
        c=self.owner;obs=current["observation"]
        try:
            action=bind_height(dict(kind="task_visualization",state=obs["state"],actions=actions),obs)
            if solved is not None:
                if obs.get("solved_joint_version")!=1 or actions is not None or cartesian is not None:
                    raise ValueError("Unexpected solved preview format")
                from jetson_cartesian import solved_preview_action
                measured=native(np.asarray(c.state.measured), c.backend.grippers).tolist()
                action=solved_preview_action(obs, measured, current["request_id"], solved, c.clock()-obs["seen"])
            action.update(table_mode=obs.get('table_mode','model_led'),workspace=obs.get('workspace'))
            if cartesian is not None:
                action['cartesian']=cartesian
                action['preview_strategy']=obs.get('preview_strategy','streaming')
                if action['preview_strategy']==STRATEGY: action['reserve_entry_version']=1
            result=await c.planning_session.request(dict(start=obs["state"],action=action))
            if self.visualization is not current or c.state.epoch!=current["epoch"]: return
            self.require_visualization()
            if c.clock()-obs["seen"]>30: raise ValueError("Visualization observation expired")
            c.check_policy_cameras(obs["cameras"],compare_sequence=False)
            if not result["ok"]: raise ValueError(result["error"])
            value=result["plan"]
            if value.get("visualization_only") is not True or value["model_id"]!=c.backend.model.id:
                raise ValueError("Visualization/model mismatch")
            if cartesian is not None:
                from cartesian_preview import audit
                audit(value.get('cartesian_ik'),cartesian,obs,c.backend.model)
            # This result is never assigned to c.state.plan or a task run.
            c.policy_delivery=dict(kind="task_visualization_ready",request_id=current["request_id"],
                generation=c.state.generation,epoch=c.state.epoch,grippers_measured=current["grippers_measured"],
                preview=value)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            if self.visualization is current:
                c.policy_delivery=dict(kind="task_visualization_failed",request_id=current["request_id"],reason=str(error))

    def match_plan(self,message):
        c=self.owner;plan=c.state.plan
        if not plan or c.state.phase!="ready" or message.get("plan_id")!=plan["id"] or message.get("digest")!=plan["digest"]:
            raise ValueError("Preview no longer matches the current trajectory")
        return plan


    def feedback(self):
        self.schedule_continuous()
        c=self.owner
        now=c.clock()
        if self.sequential():
            try: self.verify_cycle(now)
            except ValueError as error: self.pause(str(error),failed=True)
        if self.run is None or now-getattr(self,"feedback_at",0)<.1: return None
        self.feedback_at=now
        q=np.asarray(c.state.measured)
        if self.sequential() and self.cycle is not None and c.state.phase=='moving':
            samples=self.cycle.setdefault('samples',[])
            if len(samples)<64:
                sdk_target = getattr(c.backend, 'commanded_target', lambda: None)()
                samples.append(dict(elapsed=now-self.cycle['started'],
                                    feedback_elapsed=c.state.seen-self.cycle['started'],
                                    state=native(q,c.backend.grippers).tolist(),
                                    target=native(np.asarray(c.target),c.backend.gripper_target).tolist(),
                                    sdk_target=None if sdk_target is None else np.asarray(sdk_target).tolist()))
        frames=c.backend.model.transforms(q)
        tips=c.backend.model.tips(q)
        links=[frames[f"{side}_{name}"][:3,3].tolist() for side in ("left","right")
               for name in ("s2","s3","e1","e2","w0","w1","w2","gripper")]
        links=links[:8]+[tips[0].tolist()]+links[8:]+[tips[1].tolist()]
        return dict(kind="task_feedback",run_id=self.run["id"],links=links,diagnostics=list(self.trace)[-24:],
                    solved_progress=self.run.get("solved_progress"),
                    state=native(q,c.backend.grippers).tolist())

    def desktop_observation(self, message):
        c = self.owner
        self.check_identity(message)
        if (message.get("generation") != c.state.generation
                or self.run.get("desktop_plan_version") != 1
                or not c.policy_initialized
                or c.operator.mode != "arms"
                or c.operator.token != self.run.get("operator_token")
                or c.remote_authority.expired(c.state.last_authority)):
            raise ValueError("Desktop planning authority expired or changed")
        obs = self.observation
        age = c.clock() - obs["seen"] if obs else math.inf
        if (not obs or obs.get("consumed") or obs["id"] != message.get("observation_id")
                or not 0 <= age < cycle_limits(self.run)["age_s"] - TASK_OBSERVATION_RESERVE - 2.):
            raise ValueError("Desktop prediction needs a fresh observation")
        c.check_policy_cameras(obs["cameras"], compare_sequence=False)
        return obs, age

    def effective_constraints(self, source):
        from task_completion import task_constraints
        c = self.owner
        return task_constraints(source, c.backend.model.id, self.endpoint_joint_tolerance,
            c.live_tracking_degrees, c.remote_authority.timeout_ms,
            min(6., getattr(getattr(c.backend, "reset_config", None), "reset_torque_threshold", 6.)))

    def require_current_constraints(self):
        policy = self.run.get("task_constraints")
        if policy is not None and policy != self.effective_constraints(self.run):
            raise ValueError("Jetson task constraints changed during the run; stop and start a fresh task")

    def desktop_template(self, obs, age, now, inference_seconds=0.):
        self.require_current_constraints()
        c = self.owner
        run = self.run
        action = dict(
            kind="task_policy", task_guard_limits=dict(cycle_limits(run)), run_id=run["id"], state=obs["state"],
            observation_id=obs["id"], workspace=run["workspace"], table_mode=run["table_mode"],
            validator_revision=solved_validator_revision(),
             operator_direct=True,
            operator_token=run["operator_token"], task_execution_policy=TASK_EXECUTION_POLICY,
            joint_target_policy=JOINT_TARGET_POLICY)
        bind_height(action, run)
        if "task_constraints" in run:
            action["task_constraints"] = run["task_constraints"]
            action["task_remaining_s"] = max(0., run["deadline"] - now)
        if run.get("solved_joint_version")==1:
            action.update(solved_joint_version=1, solved_validator_revision=solved_validator_revision(), solved_joint_limits=run["solved_joint_limits"])
        if self.sequential():
            action['execution_strategy']=STRATEGY
            action['reserve_entry_version']=1
            action['preflight_progress'] = dict(guards=progress_guards(run.get('progress_guards')),
                                                history=self.cycle_history[-2:])
        if run.get("cartesian_execution_version") is not None:
            action.update(cartesian_execution_version=1)
            if self.continuous():
                action['cartesian_continuity_version']=1
        if self.continuous():
            action["continuity_version"] = 1
        parent = c.state.plan if c.state.phase == "moving" else None
        if run.get("solved_joint_version")==1 and obs.get("parent_plan_id")!=(parent["id"] if parent else None):
            raise ValueError("Solved observation belongs to another parent")
        if parent is not None:
            if not self.continuous():
                raise ValueError("Wait for task hold before planning a single chunk")
            delay = handoff_delay(self.planning_latency) + inference_seconds
            ref = obs.get("committed_reference")
            if ref is not None:
                if (ref["parent_plan_id"] != parent["id"] or ref["observation_id"] != obs["id"]
                    or ref["run_id"] != run["id"] or ref["generation"] != obs["generation"]):
                    raise ValueError("Committed reference parent or observation changed")
                handoff = ref["start_at"]
                delay = handoff - now
                if delay <= 0:
                    raise ValueError("Committed reference handoff expired; request fresh views")
            else:
                handoff = now + delay
            if handoff + STOP_TIME >= c.state.started + parent["duration"]:
                raise ValueError("Next prediction missed the validated handoff horizon")
            q, v, a = sample(parent, handoff - c.state.started)
            action["splice"] = dict(q=q.tolist(), v=v.tolist(), a=a.tolist(), start_at=handoff,
                                    parent_plan_id=parent["id"], handoff_delay=delay, elapsed=handoff-obs["seen"])
        else:
            self.check_task_pose(native(np.asarray(c.state.measured), c.backend.grippers), obs["state"])
            # Desktop planning accounts for its own elapsed time; age is actual age.
        if age >= cycle_limits(self.run)["age_s"] - TASK_OBSERVATION_RESERVE - 2.:
            raise ValueError("Desktop prediction needs a fresh observation")
        action["observation_budget"] = dict(version=1, age_seconds=age, force_prefix=False,
            delivery_reserve_seconds=min(3.,max(.75,self.validation_latency*1.5+.25)))
        return dict(start=list(c.state.measured), action=action), parent

    def bind_prediction(self, message, obs, template):
        c = self.owner
        latency = message.get("latency_budget")
        if type(latency) not in (int, float) or not 0.1 <= latency <= 120.:
            raise ValueError("Invalid desktop task latency budget")
        if self.run.get("solved_joint_version")==1:
            if message.get("solved_joint_version")!=1 or message.get("actions") or message.get("cartesian") is not None:
                raise ValueError("Expected workstation solved-joint submission")
            return dict(template,action=dict(template["action"],latency_budget=min(12.,latency+self.planning_latency)))
        rows = message.get("actions")
        cartesian = message.get('cartesian')
        width = 20 if cartesian is not None else 16
        if (not isinstance(rows, list) or len(rows) != 32
                or any(not isinstance(row, list) or len(row) != width or
                       any(type(q) not in (int, float) or not math.isfinite(q) for q in row) for row in rows)):
            raise ValueError("Desktop prediction requires 32 finite native action rows")
        run = self.run
        if cartesian is not None:
            from cartesian_preview import bind, execution_mode
            execution_mode(run)
            bind(cartesian,obs,c.backend.model)
            if rows!=cartesian['actions']:
                raise ValueError('Cartesian prediction values changed')
        elif run.get('cartesian_execution_version') is not None:
            raise ValueError('Cartesian task cannot submit native predictions')
        action = dict(template["action"],actions=rows,latency_budget=min(12.,latency+self.planning_latency))
        if cartesian is not None:
            action["cartesian"] = cartesian
        return dict(template,action=action)

    def desktop_request(self, message, obs, age, now):
        template,parent=self.desktop_template(obs,age,now)
        return self.bind_prediction(message,obs,template),parent

    async def serve_desktop(self, socket, token, is_owner):
        from app_motion_bridge import MAX_TASK_UPLOAD
        from websockets.exceptions import ConnectionClosed

        c = self.owner
        offer = None
        stage='handshake'
        began=c.clock()
        try:
            if getattr(c, "quic_policy", False):
                stage = "upload"
                # QUIC delivers one complete trajectory as its first message.
                # Account for time already spent on capture, inference and planning.
                observation = self.observation
                if observation is None or not is_owner():
                    raise ValueError("No active desktop task observation")
                budget = desktop_upload_budget(c.clock() - observation["seen"])
                raw = await asyncio.wait_for(socket.recv(), budget)
                if not isinstance(raw, bytes):
                    raise ValueError("Expected a binary QUIC trajectory upload")
                await self.accept_quic_chunk(raw,token,is_owner)
                await socket.send('{"ok":true}')
                return
            raw = await asyncio.wait_for(socket.recv(), 3.)
            if not isinstance(raw, str) or len(raw.encode("utf-8")) > 65536:
                raise ValueError("Invalid desktop task handshake")
            message = json.loads(raw)
            if (not isinstance(message, dict) or message.get("version") != 1 or not is_owner()
                    or not isinstance(message.get("token"), str) or not hmac.compare_digest(message["token"], token)):
                raise ValueError("Desktop task authentication refused")
            obs, age = self.desktop_observation(message)
            stage='context'
            run, epoch = self.run, c.state.epoch
            if self.desktop_offer is not None:
                raise ValueError("Another desktop trajectory is in flight")
            offer = object()
            self.desktop_offer = offer
            deadline = asyncio.get_running_loop().time() + 12.
            while True:
                obs, age = self.desktop_observation(message)
                if self.desktop_offer is not offer or self.run is not run or c.state.epoch != epoch or not is_owner():
                    raise ValueError("Desktop task context was superseded")
                profile = getattr(c, "desktop_profile", None)
                busy = self.pending is not None or self.braking or (c.operation is not None and not c.operation.done())
                now = c.clock()
                wait=self.continuation_wait()
                if wait:
                    # This observation belongs to the moving parent. Waiting
                    # until it stops would reject it as a stationary pose and
                    # waste the entire remaining trajectory. Retry with NEW views.
                    raise ValueError(wait)
                if profile is not None and not busy:
                    break
                if asyncio.get_running_loop().time() >= deadline:
                    raise ValueError("Waiting for a fresh desktop planning window")
                await asyncio.sleep(.05)
            deferred = message.get("deferred_native_version") == 1
            if deferred:
                if run.get("solved_joint_version") or message.get("actions") or message.get("cartesian"):
                    raise ValueError("Expected a target-free native planning handshake")
                requested,parent=self.desktop_template(obs,age,now)
                latency=message["latency_budget"]
                if type(latency) not in (int,float) or not 0.1<=latency<=120.:
                    raise ValueError("Invalid desktop task latency budget")
                requested["action"]["latency_budget"]=min(12.,latency+self.planning_latency)
            else:
                requested, parent = self.desktop_request(message, obs, age, now)
            request_text = json.dumps(requested, allow_nan=False, separators=(",", ":"))
            # The transfer allowance is separate from movement authority and
            # never extends an observation's existing execution lifetime.
            upload_seconds=desktop_upload_budget(age)
            response = dict(ok=True, request=request_text, profile_id=profile["profile_id"],
                            planning_budget_seconds=upload_seconds)
            if message.get("profile_id") != profile["profile_id"]:
                response["profile"] = profile
            await socket.send(json.dumps(response, allow_nan=False))
            stage='upload'
            payload = await asyncio.wait_for(socket.recv(), upload_seconds)
            if not isinstance(payload, bytes) or not 0 < len(payload) <= MAX_TASK_UPLOAD:
                raise ValueError("Expected a bounded compressed desktop trajectory")
            self.desktop_observation(message)
            if (self.desktop_offer is not offer or self.run is not run or self.observation is not obs
                    or c.state.epoch != epoch or not is_owner() or self.pending is not None
                    or self.braking or (c.operation is not None and not c.operation.done())):
                raise ValueError("Desktop task context was superseded")
            if deferred:
                if len(payload)<5:
                    raise ValueError("Truncated desktop trajectory evidence")
                size=int.from_bytes(payload[:4],"little")
                if not 0<size<=131072 or len(payload)<=4+size:
                    raise ValueError("Invalid desktop trajectory evidence length")
                evidence=json.loads(payload[4:4+size])
                request_text=evidence["request"]
                submitted=json.loads(request_text)
                bound=self.bind_prediction(dict(message,actions=submitted["action"]["actions"]),obs,requested)
                bound["action"]["latency_budget"]=requested["action"]["latency_budget"]
                if submitted!=bound:
                    raise ValueError("Desktop trajectory changed issued planning context")
                requested=bound
                payload=payload[4+size:]
            self.schedule_desktop_upload(requested,request_text,payload,parent,now,obs,run,message)
            await socket.send('{"ok":true}')
            self.diagnostic('desktop_exchange',stage='accepted',seconds=c.clock()-began,
                observation_id=obs['id'],budget_seconds=upload_seconds)
        except (ValueError, TypeError, KeyError, OverflowError, asyncio.TimeoutError) as error:
            self.diagnostic('desktop_exchange_failed',stage=stage,seconds=c.clock()-began,
                code='timeout' if isinstance(error,asyncio.TimeoutError) else 'rejected',
                reason=str(error) or 'Desktop task upload timed out')
            await socket.send(json.dumps(dict(ok=False, error=str(error) or "Desktop task upload timed out")))
        except ConnectionClosed:
            self.diagnostic('desktop_exchange_failed',stage=stage,seconds=c.clock()-began,code='channel_closed')
        finally:
            if self.desktop_offer is offer:
                self.desktop_offer = None

    async def accept_quic_chunk(self, packet, token, is_owner):
        from app_motion_bridge import MAX_TASK_UPLOAD
        import struct
        c=self.owner
        if len(packet)<5:raise ValueError('Truncated QUIC submission')
        size=struct.unpack_from('<I',packet)[0]
        if not 0<size<=131072 or not 0<len(packet)-4-size<=MAX_TASK_UPLOAD:
            raise ValueError('Invalid QUIC submission sizes')
        message=json.loads(packet[4:4+size])
        if (not isinstance(message,dict) or message.get('version')!=2 or not is_owner()
            or not isinstance(message.get('token'),str) or not hmac.compare_digest(message['token'],token)):
            raise ValueError('Invalid QUIC submission identity')
        obs,_=self.desktop_observation(message)
        offered=getattr(self,'quic_offer',None)
        if not offered:raise ValueError('No QUIC planning context')
        original,run,epoch,parent,context,key=offered
        if (original is not obs or run is not self.run or epoch!=c.state.epoch
            or context['profile_id']!=c.desktop_profile['profile_id'] or self.desktop_offer is not None
            or self.pending is not None or self.braking or (c.operation is not None and not c.operation.done())):
            raise ValueError('QUIC trajectory context superseded')
        text=message.get('request')
        if not isinstance(text,str):raise ValueError('Missing submitted planning request')
        submitted=json.loads(text)
        evidence=submitted['action']
        prediction=dict(message,actions=evidence.get('actions'),cartesian=evidence.get('cartesian'),solved_joint_version=evidence.get('solved_joint_version'))
        requested=self.bind_prediction(prediction,obs,context['request'])
        # The desktop uses the planning latency captured with the offer.
        requested['action']['latency_budget']=min(12.,message['latency_budget']+context['planning_latency'])
        if submitted!=requested:raise ValueError('QUIC trajectory changed issued planning context')
        seconds=message.get('inference_seconds',0.)
        if type(seconds) not in (int,float) or not 0<=seconds<=120.:raise ValueError('Invalid inference duration')
        self.require_desktop_parent(parent,requested["action"])
        self.quic_guard.consume(key,c.clock())
        self.schedule_desktop_upload(requested,text,packet[4+size:],parent,c.clock(),obs,run,message)
        run['quic_inference_seconds']=seconds
        self.quic_offer=None
        run['quic_cached_profile']=context['profile_id']

    def schedule_desktop_upload(self,requested,request_text,payload,parent,now,obs,run,message):
        c=self.owner
        self.require_desktop_parent(parent, requested["action"])
        if run.get("solved_joint_version")==1:
            action = dict(requested["action"])
            action["observation_budget"] = dict(action["observation_budget"], age_seconds=c.clock()-obs["seen"])
            requested = dict(requested, start=list(c.state.measured), action=action)
            if parent is None:
                # Keep the issued observation immutable for action-intent checks.
                requested["measured_grippers"] = np.asarray(c.backend.grippers).tolist()
            request_text = json.dumps(requested, allow_nan=False, separators=(",", ":"))
        obs["received_at"] = c.clock()
        obs["inference_seconds"] = message.get("inference_seconds")
        if isinstance(obs["inference_seconds"], (int,float)) and math.isfinite(obs["inference_seconds"]) and obs["inference_seconds"] >= 0:
            run["quic_inference_seconds"] = obs["inference_seconds"]
        obs["consumed"] = True
        upload = (requested, request_text, payload, parent, now)
        action = requested["action"]
        if self.continuous() or run.get("solved_joint_version")==1:
            self.diagnostic("prediction_received", observation_id=obs["id"],
                            inference_seconds=message.get("inference_seconds"), observation_age_ms=(c.clock()-obs["seen"])*1000)
            self.event("prediction_received", observation_id=obs["id"])
        if self.continuous():
            c.operation = self.validation_task = asyncio.create_task(self.plan_continuous(action, obs, upload))
        else:
            if self.sequential():
                self.event('cycle_receipt',stage='awaiting_acceptance',code='uploaded')
            c.state = replace(c.state, phase="planning", reason="Validating desktop trajectory")
            c.operation = asyncio.create_task(self.plan(action, upload))

    def require_desktop_parent(self, parent, action):
        self.require_current_constraints()
        c = self.owner
        if parent is None:
            if c.state.phase == "moving":
                raise ValueError("Stationary start changed before desktop validation")
            self.check_task_pose(native(np.asarray(c.state.measured), c.backend.grippers), action["state"])
        elif c.state.phase != "moving" or c.state.plan is not parent or c.clock() >= action["splice"]["start_at"]:
            raise ValueError("Desktop trajectory parent changed or handoff deadline missed")

    def schedule_continuous(self):
        c=self.owner
        if not self.continuous() or self.braking or self.pending is not None or self.latest_prediction is None:return
        if self.validation_task is not None and not self.validation_task.done():return
        if c.operation is not None and not c.operation.done():return
        if c.state.phase == 'moving':
            delay=handoff_delay(self.planning_latency)
            if c.clock()+delay+STOP_TIME>=c.state.started+c.state.plan['duration']:
                parent=c.state.plan['id']
                if getattr(self,'deferred_parent',None)!=parent:
                    self.deferred_parent=parent
                    self.diagnostic('handoff_deferred',parent_plan_id=parent,planning_seconds=self.planning_latency)
                return
        action,observed=self.latest_prediction;self.latest_prediction=None
        self.validation_task=asyncio.create_task(self.plan_continuous(action,observed))
        c.operation=self.validation_task

    async def plan_continuous(self,action,observed,desktop=None):
        c=self.owner;run_id=action['run_id'];epoch=c.state.epoch;began=c.clock()
        parent=None
        try:
            self.require_ready()
            if c.operator.mode!='arms' or c.operator.token!=self.run.get('operator_token'):raise ValueError('Continuous operator binding changed')
            if c.remote_authority.expired(c.state.last_authority):raise ValueError('Application movement authority expired')
            now=c.clock();age=now-observed['seen']
            if age<0 or age>=cycle_limits(self.run)["age_s"]-TASK_OBSERVATION_RESERVE-2.:raise ValueError('Prediction no longer has enough observation lifetime')
            requested=dict(action,observation_budget=dict(version=1,age_seconds=age,force_prefix=False))
            if desktop is not None:
                request, request_text, payload, parent, began = desktop
                requested = request["action"]
                self.require_desktop_parent(parent, requested)
            elif c.state.phase=='moving':
                parent=c.state.plan
                delay=handoff_delay(self.planning_latency)
                handoff=now+delay
                if handoff+STOP_TIME>=c.state.started+parent['duration']:
                    raise ValueError('Next prediction missed the validated handoff horizon')
                q,v,a=sample(parent,handoff-c.state.started)
                requested['splice']=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=handoff,
                    parent_plan_id=parent['id'],handoff_delay=delay,elapsed=handoff-observed['seen'])
            else:
                self.check_task_pose(native(np.asarray(c.state.measured),c.backend.grippers),observed['state'])
            self.diagnostic('validation_started',observation_id=observed['id'],parent_plan_id=parent['id'] if parent else None)
            self.event('validating',observation_id=observed['id'])
            if desktop is None:
                result=await c.planning_session.request(dict(start=list(c.state.measured),action=requested))
            else:
                result=await c.planning_session.request(dict(desktop_request=request_text), payload)
            if not self.run or self.run['id']!=run_id or c.state.epoch!=epoch:return
            self.planning_latency=max(.05,c.clock()-began)
            worker_seconds=result.get('worker_seconds')
            if type(worker_seconds) in (int,float) and math.isfinite(worker_seconds) and worker_seconds>=0:
                self.validation_latency=max(.05,float(worker_seconds))
            if not result['ok']:raise ValueError(result['error'])
            self.require_ready()
            if c.operator.mode!='arms' or c.operator.token!=self.run.get('operator_token'):raise ValueError('Continuous operator binding changed')
            if c.remote_authority.expired(c.state.last_authority):raise ValueError('Application movement authority expired')
            plan=dict(result['plan'],id=str(uuid.uuid4()),epoch=epoch)
            if plan.get('continuity_version')!=1 or plan.get('observation_budget')!=requested['observation_budget'] or plan.get('model_id')!=c.backend.model.id or plan.get('run_id')!=run_id or plan.get('observation_id')!=observed['id']:
                raise ValueError('Continuous plan identity or observation budget mismatch')
            require_binding(plan,self.run)
            if plan.get('approach_progress'):
                self.diagnostic('approach_planned',plan_id=plan['id'],observation_id=observed['id'],**plan['approach_progress'])
            if plan.get('geometry_prefix'):
                self.diagnostic('geometry_prefix',observation_id=observed['id'],**plan['geometry_prefix'])
            if plan.get('table_mode')!=self.run['table_mode'] or plan.get('workspace')!=self.run['workspace']:
                raise ValueError('Continuous environment binding mismatch')
            wait=max(0.,(plan.get('start_at') or c.clock())-c.clock())
            if c.clock()-observed['seen']+wait+plan['duration']+TASK_OBSERVATION_RESERVE>30.:
                raise ValueError('Continuous prefix no longer fits observation lifetime')
            if parent is not None:
                if c.state.phase!='moving' or c.state.plan is not parent or c.clock()>=plan['start_at']:
                    raise ValueError('Continuous parent changed or handoff deadline missed')
                if plan.get('task_trajectory',{}).get('parent_plan_id')!=parent['id']:
                    raise ValueError('Continuous parent binding mismatch')
                self.pending=plan;self.pending_observation=observed
            else:
                if c.state.phase=='moving':raise ValueError('Stationary start changed during validation')
                self.active_observation=observed
                c.state=replace(c.state,phase='ready',plan=plan,reason='Continuous trajectory ready')
                self.start(plan,None)
            accepted = c.clock()
            exposure = observed["seen"]
            if parent is not None and plan.get("solved_joint_version")==1:
                samples = self.run.setdefault("matched_successors", [])
                samples.append(accepted - exposure)
                del samples[:-64]
            self.diagnostic("successor_accept", observation_id=observed["id"], parent_plan_id=parent["id"] if parent else None,
                            plan_id=plan["id"], exposure_at=exposure, received_at=observed.get("received_at"),
                            accepted_at=accepted, exposure_to_accept_s=accepted-exposure,
                            handoff_at=plan.get("start_at"), handoff_margin_s=plan["start_at"]-accepted if parent else None,
                            inference_s=observed.get("inference_seconds"), validation_s=accepted-began,
                            predicted_rows=32 if plan.get("solved_joint_version")==1 else None,
                            solved_rows=plan.get("solved_count"),
                            accepted_rows=len(plan["source_row_samples"]) if "source_row_samples" in plan else None)
            self.diagnostic('validated',plan_id=plan['id'],observation_id=observed['id'],seconds=c.clock()-began,observation_to_accept_s=c.clock()-observed['seen'],worker_seconds=result.get('worker_seconds'),wire_decode_seconds=result.get('wire_decode_seconds'),stages=result.get('timings'))
            self.event('planned',plan=self.public_plan(plan),automatic=True)
        except asyncio.CancelledError:raise
        except Exception as error:
            if self.run and self.run['id']==run_id and c.state.epoch==epoch:
                self.diagnostic('candidate_rejected',reason=str(error),observation_id=observed['id'],parent_plan_id=observed.get('parent_plan_id'))
                self.event('candidate_rejected',reason=str(error),observation_id=observed['id'])
        finally:
            # Defer admission until the task has actually completed; never cancel
            # a useful validation merely because a fresher prediction arrived.
            asyncio.get_running_loop().call_soon(self.schedule_continuous)

    def public_plan(self,plan):
        # The renderer needs 10 Hz FK and joints, not the 120 Hz motor buffer.
        rows=np.asarray(plan['path16'])
        preview=rows[::12].tolist()
        if (len(rows)-1)%12:
            preview.append(rows[-1].tolist())
        return {**{k:v for k,v in plan.items() if k not in ('path','path16','velocity16','acceleration16','task_trajectory','surface_repair')},
                'preview16':preview}


    def observation_remaining(self):
        return cycle_limits(self.run)["age_s"]-(self.owner.clock()-self.observation['seen']) if self.observation else 0.

    def refresh_observation(self):
        """Retry one capture while holding, under the original still-live task intent."""
        c=self.owner
        self.require_ready()
        if c.clock()>self.run['deadline']:raise ValueError('Task time limit reached')
        if c.remote_authority.expired(c.state.last_authority):raise ValueError('Application movement authority expired')
        if c.operator.mode!='arms' or c.operator.token!=self.run.get('operator_token'):
            raise ValueError('Operator mode changed; Start again for fresh views')
        if c.state.phase=='moving':raise ValueError('Wait for task hold before refreshing views')
        if self.run.get('observation_refreshes',0)>=1:
            raise ValueError('Fresh views could not be validated in time; holding. Start again for fresh views')
        observation_id=self.observation['id']
        self.run['observation_refreshes']=self.run.get('observation_refreshes',0)+1
        self.pending=None;self.observation=None;self.reviewed=False;self.review_started=None
        c.state=replace(c.state,phase='holding',plan=None,reason='Holding for fresh task observations')
        self.event('observation_required',observation_id=observation_id)

    async def plan(self,action,desktop=None):
        c=self.owner;run_id=action['run_id'];epoch=c.state.epoch;began=c.clock()
        observed=self.observation
        direct=bool(self.run and self.run.get('execution_intent'))
        try:
            for attempt in range(2 if direct and desktop is None else 1):
                if not self.run or self.run['id']!=run_id or c.state.epoch!=epoch:return
                if desktop is not None:
                    request, request_text, payload, parent, began = desktop
                    if self.observation is not observed:return
                    self.require_desktop_parent(parent, request["action"])
                    budget = request["action"]["observation_budget"]
                    requested = request["action"]
                elif direct:
                    if self.observation is not observed:return
                    if self.observation_remaining()<6.+TASK_OBSERVATION_RESERVE:
                        self.refresh_observation();return
                    budget=dict(version=1,age_seconds=max(0.,c.clock()-observed['seen']),force_prefix=attempt>0)
                    requested=dict(action,observation_budget=budget)
                else:requested=action
                if desktop is None:
                    result=await c.planning_session.request(dict(start=list(c.state.measured),action=requested))
                else:
                    result=await c.planning_session.request(dict(desktop_request=request_text), payload)
                if not self.run or self.run['id']!=run_id or c.state.epoch!=epoch:return
                if direct and self.observation is not observed:return
                if not result['ok']:raise ValueError(result['error'])
                self.planning_latency=max(.05,c.clock()-began)
                self.require_ready()
                plan=dict(result['plan'],id=str(uuid.uuid4()),epoch=epoch)
                if plan['model_id']!=c.backend.model.id or plan['run_id']!=run_id:
                    raise ValueError('Task planner identity mismatch')
                require_binding(plan,self.run)
                if plan.get('table_mode','measured')!=self.run['table_mode'] or plan.get('workspace')!=self.run['workspace']:
                    raise ValueError('Task planner environment binding mismatch')
                if direct:
                    if plan.get('observation_budget')!=budget:
                        raise ValueError('Task planner does not support observation execution budgets; update matching app and adapter')
                    if plan.get('task_execution_policy')!=TASK_EXECUTION_POLICY or plan.get('fresh_after_hold') is not True or plan['start_at'] is not None:
                        raise ValueError('Task planner did not preserve bounded execution and fresh observation policy')
                    # SDK validation and transport also consume time. A late full
                    # chunk gets one fresh six-second replan, never a time-compressed path.
                    if self.observation_remaining()<plan['duration']+TASK_OBSERVATION_RESERVE:
                        if desktop is None and attempt==0 and 'task_prefix' not in plan and self.observation_remaining()>=6.+TASK_OBSERVATION_RESERVE:
                            continue
                        self.refresh_observation();return
                elif self.observation and c.clock()-self.observation['seen']>cycle_limits(self.run)["age_s"]:
                    raise ValueError('Observation expired during validation')
                break
            if self.sequential():
                if not strategy(plan): raise ValueError('Sequential plan strategy mismatch')
                self.event('cycle_receipt',stage='accepted',plan_id=plan['id'],
                    duration=plan['duration'],validation_seconds=c.clock()-began,
                    worker_seconds=result.get('worker_seconds'),stages=result.get('timings'))
            if plan['start_at'] is not None:
                if c.state.phase!='moving' or c.clock()>=plan['start_at']:
                    raise ValueError('Replacement missed its execution deadline')
                self.pending=plan
                self.event('planned',plan=self.public_plan(plan),automatic=True)
            else:
                self.check_task_pose(native(np.asarray(c.state.measured),c.backend.grippers),plan['native_start'])
                c.state=replace(c.state,phase='ready',plan=plan,reason='Motion preview ready')
                automatic=bool(self.run.get('execution_intent')) or (self.run['mode']=='continuous' and not self.run['preview_first']) or self.run['returning']
                if self.sequential():
                    self.event('planned',plan=self.public_plan(plan),automatic=automatic)
                    if automatic:self.start(plan,None)
                else:
                    if automatic:self.start(plan,None)
                    self.event('planned',plan=self.public_plan(plan),automatic=automatic)
            if desktop is not None:
                self.diagnostic('validated',plan_id=plan['id'],observation_id=observed['id'],seconds=c.clock()-began,observation_to_accept_s=c.clock()-observed['seen'],
                                worker_seconds=result.get('worker_seconds'),wire_decode_seconds=result.get('wire_decode_seconds'),
                                stages=result.get('timings'))
        except asyncio.CancelledError:
            raise
        except Exception as error:
            if self.run and self.run['id']==run_id:
                if self.sequential() and c.state.epoch==epoch and c.state.phase!='moving':
                    self.cycle_rejections+=1
                    self.event('cycle_receipt',stage='rejected',code='validation_rejected',reason=str(error))
                    if self.cycle_rejections>=cycle_limits(self.run)["rejection_count"] and self.run["progress_guards"]["rejections"]:
                        self.pause(f'No feasible movement: {self.cycle_rejections} rejected cycles. '+str(error),failed=True)
                    else:
                        c.state=replace(c.state,phase='holding',plan=None,reason='Holding after rejected cycle')
                        self.run['observation_after']=c.clock()
                        self.event('cycle_retry',reason=str(error))
                else:self.pause('Validation failed: '+str(error),failed=True)

    def start(self,plan,message):
        c=self.owner
        self.require_ready()
        if c.clock()>self.run["deadline"]: raise ValueError("Task time limit reached")
        require_binding(plan,self.run)
        check_rows(c.backend.model,[c.state.measured],height_floor(plan),surfaces=arm_surface_lows if self.run.get("solved_joint_version")==1 else task_surface_lows)
        if plan.get("table_mode","measured")!=self.run["table_mode"] or plan.get("workspace")!=self.run["workspace"]:
            raise ValueError("Task plan environment changed; start a new task")
        # Authority is separate from model output; continuous/return was granted by task_begin.
        if c.remote_authority.expired(c.state.last_authority):
            raise ValueError("Application movement authority expired")
        observation=self.active_observation if self.continuous() else self.observation
        if observation:
            if c.clock()-observation["seen"]>cycle_limits(self.run)["age_s"]: raise ValueError("Observation expired")
            if self.run.get('execution_intent') and cycle_limits(self.run)["age_s"]-(c.clock()-observation['seen'])<plan['duration']+TASK_OBSERVATION_RESERVE:
                raise ValueError('Observation has insufficient lifetime for this move; holding. Start again for fresh views')
            c.check_policy_cameras(observation["cameras"],compare_sequence=False)
        self.check_task_pose(native(np.asarray(c.state.measured),c.backend.grippers),plan["native_start"])
        c.backend.begin_rest_guard(min(6.,getattr(getattr(c.backend,"reset_config",None),"reset_torque_threshold",6.)))
        c.state=replace(c.state,phase="moving",plan=plan,started=c.clock(),reason="Returning to saved start" if self.run["returning"] else "Executing task")
        self.reviewed=False;self.review_started=None
        self.run["preview_first"]=False
        self.run['observation_refreshes']=0
        if self.sequential():
            self.cycle_rejections=0
            initial=native(np.asarray(c.state.measured),c.backend.grippers).tolist()
            commanded=describe(c.backend.model,initial,plan['native_target'])
            self.cycle=dict(id=observation['id'],plan_id=plan['id'],before=initial,
                target=plan['native_target'],started=c.clock(),duration=plan['duration'],
                commanded=commanded,
                settling_at=endpoint_hold(plan),settled_since=None,settled=False)
            self.event('cycle_receipt',stage='moving',plan_id=plan['id'],started=c.state.started,
                state=initial,target=plan['native_target'],planned_motion=commanded)

    def verify_cycle(self,now):
        c=self.owner;cycle=self.cycle
        if cycle is None or 'stopped' not in cycle:return
        self.require_ready()
        if c.state.phase!='holding' or c.remote_authority.expired(c.state.last_authority):
            self.pause('Cycle verification lost holding authority',failed=True);return
        measured=native(np.asarray(c.state.measured),c.backend.grippers).tolist()
        response=endpoint_response(c.backend.model,measured,cycle['target'],height_floor(self.run),self.endpoint_joint_tolerance, full_arm=self.run.get('solved_joint_version')==1, position_mm=position_tolerance(self.run), limits=cycle_limits(self.run))
        if not cycle.get('settled') or not response['settled']:
            self.pause('Cycle endpoint lost settling before verification: '+endpoint_failure_summary(response,self.endpoint_joint_tolerance)+'; hold retained',failed=True)
            return
        commanded=cycle.get('commanded')
        if commanded is None:commanded=describe(c.backend.model,cycle['before'],cycle['target'])
        outcome=dict(commanded=commanded,
                     achieved=describe(c.backend.model,cycle['before'],measured))
        self.cycle_history=(self.cycle_history+[outcome])[-3:]
        guards=self.run["progress_guards"]
        reason=progress_outcome(self.cycle_history, negligible=guards["negligible"], reversing=guards["reversing"],
                                measured_response=guards.get("measured_response", True), limits=cycle_limits(self.run))
        self.event('cycle_receipt',stage='completed',plan_id=cycle['plan_id'],state=measured,
                   seconds=now-cycle['started'],outcome=outcome,endpoint_error=response,
                   settled_seconds=cycle.get('endpoint_error',{}).get('stable_seconds',cycle['stopped']-cycle['settled_since']),
                   measured_samples=cycle.get('samples',[]))
        self.diagnostic('cycle_completed',cycle_id=cycle['id'],plan_id=cycle['plan_id'],outcome=outcome)
        self.cycle=None
        if reason:
            self.pause(reason,failed=True)
            return
        self.run['observation_after']=now
        if self.run['execution_intent']=='one_chunk':
            run_id=self.run['id'];receipts=list(self.deliveries)
            self.completed_runs.append((c.state.generation,run_id))
            self.cancel();c.remote_authority.revoke()
            c.state=replace(c.state,last_authority=0,reason='Cycle complete; holding')
            self.deliveries.extend(receipts)
            self.deliveries.append(dict(kind='task_chunk_complete',run_id=run_id))
        else:
            self.event('segment_complete',plan_id=cycle['plan_id'])
            self.observation=None

    def pause(self,reason,failed=False):
        self.clear_quic_offer()
        c=self.owner
        if not self.run: return
        run_id=self.run["id"]
        self.pending=None
        self.pending_observation=None;self.latest_prediction=None
        if c.operation is not None and c.operation is not asyncio.current_task() and not c.operation.done():
            c.operation.cancel()
        if c.state.phase=="moving" and c.state.plan.get("task") is True:
            q,v,a=braking_samples(c.state.plan,c.clock()-c.state.started)
            original=c.state.plan
            stopped=dict(original,path=q[:,ARM_SLOTS].tolist(),path16=q.tolist(),velocity16=v.tolist(),
                acceleration16=a.tolist(),start=q[0,ARM_SLOTS].tolist(),target=q[-1,ARM_SLOTS].tolist(),
                native_target=q[-1].tolist(),duration=STOP_TIME)
            c.state=replace(c.state,plan=stopped,started=c.clock(),reason=reason)
            self.braking=True;self.run["stop_reason"]=reason;self.run["stop_failed"]=failed
        else:
            receipts=list(self.deliveries) if self.sequential() else []
            c.stop(reason)
            c.policy_delivery=dict(kind="task_failed" if failed else "task_paused",run_id=run_id,reason=reason)
            if receipts:
                # Preserve final measured evidence before the terminal notification.
                # stop() has already revoked authority and cleared the run.
                self.deliveries.extend(receipts)
                self.deliveries.append(c.policy_delivery)
                c.policy_delivery=None

    def advance(self,now):
        c=self.owner
        if not self.run:
            c.stop("Task authority revoked");return
        if now>self.run["deadline"] and not self.braking:
            self.pause("Task time limit reached",failed=True)
        observation=self.active_observation if self.continuous() else self.observation
        if observation and now-observation["seen"]>30 and not self.braking:
            self.pause("Observation expired during motion; holding. Start again for fresh views",failed=True)
        if observation and now-self.last_camera_check>=.1:
            self.last_camera_check=now
            try: c.check_policy_cameras(observation["cameras"],compare_sequence=False)
            except ValueError as error:
                c.stop(str(error));return
        if self.pending and now>=self.pending["start_at"] and not self.braking:
            plan_parent=c.state.plan
            candidate=self.pending;self.pending=None
            try:
                require_binding(candidate,self.run)
                check_rows(c.backend.model,[c.state.measured],height_floor(candidate),surfaces=arm_surface_lows if candidate.get("solved_joint_version")==1 else task_surface_lows)
            except ValueError as error:
                c.stop(str(error));return
            if self.continuous():
                self.require_ready()
                if c.remote_authority.expired(c.state.last_authority) or c.operator.mode!='arms' or c.operator.token!=self.run.get('operator_token'):
                    c.stop('Continuous handoff authority or operator binding expired');return
                boundary=sample(plan_parent,candidate['start_at']-c.state.started)
                if any(np.max(np.abs(wanted-np.asarray(candidate[key][0])))>1e-9 for wanted,key in zip(boundary,('path16','velocity16','acceleration16'))):
                    c.stop('Continuous handoff motion state no longer matches');return
            expected,_,_=sample(c.state.plan,candidate["start_at"]-c.state.started)
            if np.max(np.abs(expected-np.asarray(candidate["native_start"])))>1e-5:
                c.stop("Replacement start no longer matches current motion");return
            parent_elapsed=candidate['start_at']-c.state.started
            c.state=replace(c.state,plan=candidate,started=candidate["start_at"])
            if self.continuous():
                if candidate.get('task_trajectory',{}).get('parent_plan_id')!=plan_parent['id'] or self.pending_observation is None:
                    c.stop('Continuous parent or observation lost before handoff');return
                self.active_observation=self.pending_observation;self.pending_observation=None
                observation=self.active_observation
                if now-observation['seen']+candidate['duration']+TASK_OBSERVATION_RESERVE>30.:
                    c.stop('Continuous successor observation expired before handoff');return
                self.diagnostic('handoff',observation_id=observation['id'],exposure_to_handoff_s=now-observation['seen'],handoff_lateness_s=now-candidate['start_at'],plan_id=candidate['id'],parent_plan_id=plan_parent['id'],parent_elapsed_s=parent_elapsed,measured_joints=list(c.state.measured))
            self.event("replaced",plan_id=candidate["id"])
            self.schedule_continuous()
        plan=c.state.plan
        elapsed=now-c.state.started
        q,velocity,_=sample(plan,elapsed)
        arm_target=q[ARM_SLOTS]
        joint, jaw_error = c.remote_authority.tracking(c.state.measured, arm_target, c.live_tracking_degrees,
                                                     (c.backend.grippers, q[GRIP_SLOTS]))
        if joint is not None:
            name=c.backend.model.names[joint]
            measured=math.degrees(c.state.measured[joint])
            target=math.degrees(arm_target[joint])
            error=math.degrees(abs(c.state.measured[joint]-arm_target[joint]))
            feedback_age=(now-c.state.seen)*1000
            sdk_target=getattr(c.backend,'commanded_target',lambda:None)()
            self.diagnostic('joint_tracking_failure',plan_id=plan['id'],joint=name,joint_index=joint,
                measured_deg=measured,target_deg=target,error_deg=error,tracking_limit_deg=c.live_tracking_degrees,
                previous_target_deg=math.degrees(c.target[joint]) if c.target is not None else None,
                sdk_target_deg=math.degrees(sdk_target[joint]) if sdk_target is not None else None,
                target_velocity_deg_s=math.degrees(velocity[ARM_SLOTS[joint]]),
                elapsed_s=elapsed,feedback_age_ms=feedback_age)
            c.stop(f"Task joint tracking error exceeds {c.live_tracking_degrees:g} degrees: {name} {error:.2f} deg "
                   f"(measured {measured:.2f}, target {target:.2f}; feedback {feedback_age:.1f} ms)")
            return
        if jaw_error:
            c.stop("Task gripper tracking error exceeds native tolerance");return
        c.target=arm_target;c.backend.gripper_target=q[GRIP_SLOTS]
        if self.sequential() and not self.braking and not self.run['returning']:
            cycle=self.cycle
            if cycle is None:
                c.stop('Sequential execution lost its bound cycle; hold retained');return
            if elapsed>=cycle['settling_at']:
                if 'settling_started' not in cycle:
                    cycle['settling_started']=now
                    self.event('cycle_receipt',stage='verifying',plan_id=plan['id'])
                limits=cycle_limits(self.run)
                response=endpoint_response(c.backend.model,native(np.asarray(c.state.measured),c.backend.grippers),
                                           cycle['target'],height_floor(self.run),self.endpoint_joint_tolerance, full_arm=self.run.get('solved_joint_version')==1, position_mm=position_tolerance(self.run), limits=limits)
                cycle['endpoint_error']=response
                evidence=advance_settling(cycle.get('settling_evidence',EndpointSettling()),response,
                                         c.state.seen,c.state.started+cycle['settling_at'])
                cycle['settling_evidence']=evidence
                cycle['settled_since']=evidence.since
                cycle['settled']=evidence.stable_seconds>=limits['stable_ms']/1000.
                response.update(stable_seconds=evidence.stable_seconds,
                    longest_stable_seconds=evidence.longest_seconds,
                    stationary_seconds=elapsed-cycle['settling_at'],
                    last_unsettled_error=evidence.last_failure)
        if plan.get("solved_joint_version")==1 and not self.braking:
            import bisect
            count=bisect.bisect_right(plan["source_row_samples"],int(max(0.,elapsed)*120))
            previous = self.run.get("solved_progress") or {}
            if previous.get("plan_id") != plan["id"] or previous.get("consumed_count") != count:
                self.diagnostic("source_progress",plan_id=plan["id"],observation_id=plan["observation_id"],
                                parent_plan_id=plan.get("task_trajectory",{}).get("parent_plan_id"),
                                first_source_index=plan["source_row_start"],executed_rows=count,
                                solved_rows=plan["solved_count"],accepted_rows=len(plan["source_row_samples"]),predicted_rows=32)
            self.run["solved_progress"]=dict(plan_id=plan["id"],observation_id=plan["observation_id"],
                source_count=32,solved_count=plan["solved_count"],first_source_index=plan["source_row_start"],consumed_count=count)
        if elapsed>=plan["duration"]:
            run_id=self.run["id"];returning=self.run["returning"];mode=self.run["mode"]
            stopped=self.braking;reason=self.run.get("stop_reason","")
            failed=self.run.get("stop_failed",False)
            if np.max(np.abs(c.backend.grippers-q[GRIP_SLOTS]))>.03:
                c.stop("Task gripper tracking failed");return
            if self.sequential() and not stopped and not returning:
                # Retain the independently validated endpoint, including jaws.
                # Settling already ran inside the trajectory's stationary tail,
                # with the normal moving-phase watchdog/tracking/height guards.
                c.state=replace(c.state,phase='holding',plan=None,reason='Verifying settled endpoint')
                if not self.cycle['settled']:
                    response=self.cycle.get('endpoint_error',{})
                    reason=('Cycle endpoint did not settle inside the eight-second budget: '
                            f'{endpoint_failure_summary(response,self.endpoint_joint_tolerance)}; hold retained')
                    self.diagnostic('endpoint_settling_failed',plan_id=plan['id'],**response)
                    self.event('cycle_receipt',stage='rejected',plan_id=plan['id'],reason=reason,
                               endpoint_error=response,state=native(np.asarray(c.state.measured),c.backend.grippers).tolist(),
                               measured_samples=self.cycle.get('samples',[]))
                    self.pause(reason,failed=True)
                    return
                self.cycle['stopped']=now
                return
            if self.run.get('execution_intent')=='one_chunk' and not stopped and not returning:
                progress=self.run.get('solved_progress')
                self.cancel();c.remote_authority.revoke()
                c.target=np.asarray(c.state.measured).copy();c.backend.gripper_target=c.backend.grippers.copy()
                c.state=replace(c.state,phase='holding',plan=None,last_authority=0,reason='Chunk complete; holding')
                c.policy_delivery=dict(kind='task_chunk_complete',run_id=run_id)
                if progress is not None: c.policy_delivery['solved_progress']=progress
                return
            if self.run.get('execution_intent')=='continuous' and not stopped and not returning:
                # The endpoint has zero velocity/acceleration. Retain this explicit
                # run's authority, discard every unused prediction, then observe again.
                self.pending=None
                if self.continuous():
                    self.active_observation=None;self.pending_observation=None
                    self.diagnostic('buffer_underrun',plan_id=plan['id'],elapsed_s=elapsed,measured_joints=list(c.state.measured))
                else:self.observation=None
                c.target=np.asarray(c.state.measured).copy();c.backend.gripper_target=c.backend.grippers.copy()
                c.state=replace(c.state,phase='holding',plan=None,reason='Holding for fresh task observations')
                self.event('segment_complete',plan_id=plan['id'])
                self.schedule_continuous()
                return
            if stopped or returning or mode=="continuous":
                c.stop(reason or ("At start · stopped" if returning else "Next inference missed the motion horizon"))
                c.policy_delivery=dict(kind="task_returned" if returning and not stopped else "task_failed" if failed or not stopped else "task_paused",
                    run_id=run_id,reason=reason or ("At start · stopped" if returning else "Next inference missed the motion horizon"))
            else:
                c.state=replace(c.state,phase="holding",plan=None,reason="Reviewed motion complete")
                self.observation=None
                self.event("segment_complete")
