"""Task authority and single replacement slot, owned by the arm transport.

Inference stays on the workstation; trajectory validation stays in the existing
isolated planner process. Stop invalidates run identity and cancels planning.
"""
import asyncio
from collections import deque
from dataclasses import replace
import hmac
import json
import math
import uuid
import numpy as np
from native_actions import native, ARM_SLOTS, GRIP_SLOTS, task_workspace, TASK_EXECUTION_POLICY, JOINT_TARGET_POLICY, TASK_OBSERVATION_TIMEOUT, TASK_OBSERVATION_RESERVE
from task_trajectory import sample, braking_samples, STOP_TIME
from tip_height import height_floor, bind_height, check_rows, require_binding, VERSION as SURFACE_VERSION, MARGIN as SURFACE_MARGIN, GEOMETRY_ID as SURFACE_GEOMETRY

class TaskExecutor:
    def __init__(self, owner):
        self.owner=owner
        self.run=None
        self.pending=None
        self.latest_prediction=None
        self.active_observation=None
        self.pending_observation=None
        self.deliveries=deque()
        self.trace=deque(maxlen=256)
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

    def continuous(self):
        return bool(self.run and self.run.get('continuity_version')==1)

    def diagnostic(self,kind,**values):
        self.trace.append(dict(at=self.owner.clock(),kind=kind,**values))

    def event(self, kind, **values):
        value=dict(kind="task_"+kind,run_id=(self.run or {}).get("id"),**values)
        if self.continuous():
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

    def cancel(self):
        self.cancel_visualization()
        self.run=None; self.pending=None; self.observation=None; self.review_started=None;self.reviewed=False
        self.braking=False
        self.latest_prediction=None;self.active_observation=None;self.pending_observation=None
        self.desktop_offer=None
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
            self.event("capabilities",version=1,continuous=True,return_to_start=True,model_led_workspace=True,operator_modes_version=1,surface_recovery_version=1,elbow_splay_version=1,pose_retraction_version=1,splayed_table_ready_version=1,pose_scene_override_version=1,pose_depth_version=1,stereo_review_version=1,bounded_task_prefix_version=1,observation_budget_version=1,joint_target_policy=JOINT_TARGET_POLICY,continuity_version=1,tip_height_version=SURFACE_VERSION,gripper_surface_margin=SURFACE_MARGIN,gripper_surface_geometry=SURFACE_GEOMETRY)
            return
        if kind in ("task_begin","task_return"):
            self.require_ready()
            if message.get("source_epoch") != c.state.epoch: raise ValueError("Task start was superseded by Freeze")
            if kind=="task_begin" and not c.policy_initialized:
                raise ValueError("Initialize policy and grippers explicitly before tasks")
            if c.state.phase not in ("holding","ready"):
                raise ValueError("Freeze and wait for holding before starting a task")
            intent=message.get('execution_intent') or None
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
            floor=height_floor(message)
            check_rows(c.backend.model,[c.state.measured],floor)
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
            self.run=dict(id=run_id,deadline=now+limit,mode=mode,table_mode=table_mode,workspace=table,execution_intent=intent,operator_token=message.get("operator_token"),
                          task=message.get("task","Return to saved start"),returning=kind=="task_return",preview_first=message.get("preview_first") is True,
                          continuity_version=continuity,desktop_plan_version=desktop)
            bind_height(self.run,message)
            if kind=="task_return":
                action=dict(kind="task_return",run_id=run_id,state=native(np.asarray(c.state.measured),c.backend.grippers).tolist(),
                            target=message["target"],workspace=table)
                bind_height(action,self.run)
                c.state=replace(c.state,phase="planning",reason="Planning return to saved start")
                c.operation=asyncio.create_task(self.plan(action))
                self.event("begun")
            else: self.event("begun")
            return
        self.check_identity(message)
        if kind=="task_observe":
            if self.braking: raise ValueError("Wait for controlled hold")
            if self.run.get('execution_intent') and not self.continuous() and c.state.phase=='moving':
                raise ValueError('Wait for task hold before capturing fresh observations')
            cameras=message["cameras"]
            await c.read_state()
            times=c.task_snapshot_times(cameras)
            sources={camera["slot"]:camera["source_id"] for camera in cameras}
            previous=self.run.get("camera_sources")
            if previous is not None and previous!=sources: raise ValueError("Camera source changed during the run")
            self.run["camera_sources"]=sources
            seen=sum(times)/len(times)
            if max(times)-min(times)>.15: raise ValueError("Policy views are not synchronized within 150 ms")
            history=list(self.pose_history)
            if not history: raise ValueError("Measured pose history unavailable")
            before=[x for x in history if x[0]<=seen]
            after=[x for x in history if x[0]>=seen]
            if before and after:
                a,b=before[-1],after[0]
                if b[0]-a[0]>.1: raise ValueError("Pose history gap at camera exposure")
                state=a[1] if b[0]==a[0] else a[1]+(b[1]-a[1])*(seen-a[0])/(b[0]-a[0])
            else:
                nearest=min(history,key=lambda x:abs(x[0]-seen))
                if abs(nearest[0]-seen)>.05: raise ValueError("Camera/pose timestamp mismatch")
                state=nearest[1]
            self.observation=dict(id=str(uuid.uuid4()),seen=seen,state=state.tolist(),cameras=cameras,
                generation=c.state.generation,model_id=c.backend.model.id,
                transfer_age_ms=(c.clock()-min(times))*1000)
            if self.run.get("desktop_plan_version")==1:
                self.observation["desktop_plan_version"]=1
            self.diagnostic("observation",observation_id=self.observation["id"],age_ms=(now-seen)*1000)
            self.event("observation",observation=self.observation)
        elif kind=="task_predict":
            if self.run.get("desktop_plan_version")==1:
                raise ValueError("This task requires direct desktop trajectory submission")
            obs=self.observation
            if not obs or obs.get("consumed") or message.get("observation_id")!=obs["id"] or now-obs["seen"]>30:
                raise ValueError("Expired or superseded task observation")
            c.check_policy_cameras(obs["cameras"],compare_sequence=False)
            if c.operation is not None and not c.operation.done() and not self.continuous():
                raise ValueError("Only one task validation may be in flight")
            action=dict(kind="task_policy",run_id=self.run["id"],state=obs["state"],actions=message["actions"],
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
                handoff=now+max(.75,self.planning_latency*1.5+.25)
                if handoff+STOP_TIME>=c.state.started+plan["duration"]:
                    raise ValueError("Insufficient validated motion remains for replacement")
                q,v,a=sample(plan,handoff-c.state.started)
                action["splice"]=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=handoff,
                    elapsed=handoff-obs["seen"],blend=max(1.,self.planning_latency))
            else:
                c.check_policy_pose(native(np.asarray(c.state.measured),c.backend.grippers),obs["state"])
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
            c.check_policy_cameras(cameras,compare_sequence=False)
            await c.read_state()
            times=[]
            for camera in cameras:
                health=c.interlock.read_snapshot(".camera-"+camera["slot"])
                captured=next((x["seen"] for x in health["history"] if x["sequence"]==camera["sequence"]),None)
                if captured is None or not 0<=c.clock()-captured<=5:
                    raise ValueError("Visualization snapshot transfer expired; request a new preview")
                times.append(captured)
            seen=sum(times)/len(times)
            if max(times)-min(times)>.15:
                raise ValueError("Visualization views are not synchronized within 150 ms")
            history=list(self.pose_history)
            before=[x for x in history if x[0]<=seen]
            after=[x for x in history if x[0]>=seen]
            if before and after:
                a,b=before[-1],after[0]
                if b[0]-a[0]>.1: raise ValueError("Pose history gap at camera exposure")
                state=a[1] if b[0]==a[0] else a[1]+(b[1]-a[1])*(seen-a[0])/(b[0]-a[0])
            else:
                if not history: raise ValueError("Measured pose history unavailable")
                nearest=min(history,key=lambda x:abs(x[0]-seen))
                if abs(nearest[0]-seen)>.05: raise ValueError("Camera/pose timestamp mismatch")
                state=nearest[1]
            obs=dict(id=str(uuid.uuid4()),seen=seen,state=state.tolist(),cameras=cameras,
                     generation=c.state.generation,model_id=c.backend.model.id)
            bind_height(obs,message)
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
            current["consumed"]=True
            self.visualization_job=asyncio.create_task(self.render_visualization(current,message["actions"]))

    async def render_visualization(self,current,actions):
        c=self.owner;obs=current["observation"]
        try:
            action=bind_height(dict(kind="task_visualization",state=obs["state"],actions=actions),obs)
            result=await c.planning_session.request(dict(start=obs["state"],action=action))
            if self.visualization is not current or c.state.epoch!=current["epoch"]: return
            self.require_visualization()
            if c.clock()-obs["seen"]>30: raise ValueError("Visualization observation expired")
            c.check_policy_cameras(obs["cameras"],compare_sequence=False)
            if not result["ok"]: raise ValueError(result["error"])
            value=result["plan"]
            if value.get("visualization_only") is not True or value["model_id"]!=c.backend.model.id:
                raise ValueError("Visualization/model mismatch")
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
        if self.run is None or now-getattr(self,"feedback_at",0)<.1: return None
        self.feedback_at=now
        q=np.asarray(c.state.measured)
        frames=c.backend.model.transforms(q)
        tips=c.backend.model.tips(q)
        links=[frames[f"{side}_{name}"][:3,3].tolist() for side in ("left","right")
               for name in ("s2","s3","e1","e2","w0","w1","w2","gripper")]
        links=links[:8]+[tips[0].tolist()]+links[8:]+[tips[1].tolist()]
        return dict(kind="task_feedback",run_id=self.run["id"],links=links,diagnostics=list(self.trace)[-24:],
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
                or not 0 <= age < TASK_OBSERVATION_TIMEOUT - TASK_OBSERVATION_RESERVE - 2.):
            raise ValueError("Desktop prediction needs a fresh observation")
        c.check_policy_cameras(obs["cameras"], compare_sequence=False)
        return obs, age

    def desktop_request(self, message, obs, age, now):
        c = self.owner
        latency = message.get("latency_budget")
        if type(latency) not in (int, float) or not 0.1 <= latency <= 120.:
            raise ValueError("Invalid desktop task latency budget")
        rows = message.get("actions")
        if (not isinstance(rows, list) or len(rows) != 32
                or any(not isinstance(row, list) or len(row) != 16 or
                       any(type(q) not in (int, float) or not math.isfinite(q) for q in row) for row in rows)):
            raise ValueError("Desktop prediction requires 32 finite native action rows")
        run = self.run
        action = dict(
            kind="task_policy", run_id=run["id"], state=obs["state"], actions=rows,
            observation_id=obs["id"], workspace=run["workspace"], table_mode=run["table_mode"],
            latency_budget=min(12., latency + self.planning_latency), operator_direct=True,
            operator_token=run["operator_token"], task_execution_policy=TASK_EXECUTION_POLICY,
            joint_target_policy=JOINT_TARGET_POLICY)
        bind_height(action, run)
        if self.continuous():
            action["continuity_version"] = 1
        parent = c.state.plan if c.state.phase == "moving" else None
        if parent is not None:
            if not self.continuous():
                raise ValueError("Wait for task hold before planning a single chunk")
            delay = max(.75, self.planning_latency * 1.5 + .25)
            handoff = now + delay
            if handoff + STOP_TIME >= c.state.started + parent["duration"]:
                raise ValueError("Next prediction missed the validated handoff horizon")
            q, v, a = sample(parent, handoff - c.state.started)
            action["splice"] = dict(q=q.tolist(), v=v.tolist(), a=a.tolist(), start_at=handoff,
                                    parent_plan_id=parent["id"], handoff_delay=delay, elapsed=handoff-obs["seen"])
        else:
            c.check_policy_pose(native(np.asarray(c.state.measured), c.backend.grippers), obs["state"])
            # Desktop planning accounts for its own elapsed time; age is actual age.
        if age >= TASK_OBSERVATION_TIMEOUT - TASK_OBSERVATION_RESERVE - 2.:
            raise ValueError("Desktop prediction needs a fresh observation")
        action["observation_budget"] = dict(version=1, age_seconds=age, force_prefix=False,
            delivery_reserve_seconds=min(3.,max(.75,self.validation_latency*1.5+.25)))
        return dict(start=list(c.state.measured), action=action), parent

    async def serve_desktop(self, socket, token, is_owner):
        from app_motion_bridge import MAX_TASK_UPLOAD

        c = self.owner
        offer = None
        try:
            raw = await asyncio.wait_for(socket.recv(), 3.)
            if not isinstance(raw, str) or len(raw.encode("utf-8")) > 65536:
                raise ValueError("Invalid desktop task handshake")
            message = json.loads(raw)
            if (not isinstance(message, dict) or message.get("version") != 1 or not is_owner()
                    or not isinstance(message.get("token"), str) or not hmac.compare_digest(message["token"], token)):
                raise ValueError("Desktop task authentication refused")
            obs, age = self.desktop_observation(message)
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
                if c.state.phase == "moving" and self.continuous():
                    delay = max(.75, self.planning_latency * 1.5 + .25)
                    busy |= now + delay + STOP_TIME >= c.state.started + c.state.plan["duration"]
                if profile is not None and not busy:
                    break
                if asyncio.get_running_loop().time() >= deadline:
                    raise ValueError("Waiting for a fresh desktop planning window")
                await asyncio.sleep(.05)
            requested, parent = self.desktop_request(message, obs, age, now)
            request_text = json.dumps(requested, allow_nan=False, separators=(",", ":"))
            response = dict(ok=True, request=request_text, profile_id=profile["profile_id"])
            if message.get("profile_id") != profile["profile_id"]:
                response["profile"] = profile
            await socket.send(json.dumps(response, allow_nan=False))
            payload = await asyncio.wait_for(socket.recv(), 12.)
            if not isinstance(payload, bytes) or not 0 < len(payload) <= MAX_TASK_UPLOAD:
                raise ValueError("Expected a bounded compressed desktop trajectory")
            self.desktop_observation(message)
            if (self.desktop_offer is not offer or self.run is not run or self.observation is not obs
                    or c.state.epoch != epoch or not is_owner() or self.pending is not None
                    or self.braking or (c.operation is not None and not c.operation.done())):
                raise ValueError("Desktop task context was superseded")
            self.require_desktop_parent(parent, requested["action"])
            obs["consumed"] = True
            upload = (requested, request_text, payload, parent, now)
            action = requested["action"]
            if self.continuous():
                self.diagnostic("prediction_received", observation_id=obs["id"],
                                inference_seconds=message.get("inference_seconds"), observation_age_ms=(c.clock()-obs["seen"])*1000)
                self.event("prediction_received", observation_id=obs["id"])
                c.operation = self.validation_task = asyncio.create_task(self.plan_continuous(action, obs, upload))
            else:
                c.state = replace(c.state, phase="planning", reason="Validating desktop trajectory")
                c.operation = asyncio.create_task(self.plan(action, upload))
            await socket.send('{"ok":true}')
        except (ValueError, TypeError, OverflowError, asyncio.TimeoutError) as error:
            await socket.send(json.dumps(dict(ok=False, error=str(error) or "Desktop task upload timed out")))
        finally:
            if self.desktop_offer is offer:
                self.desktop_offer = None

    def require_desktop_parent(self, parent, action):
        c = self.owner
        if parent is None:
            if c.state.phase == "moving":
                raise ValueError("Stationary start changed before desktop validation")
            c.check_policy_pose(native(np.asarray(c.state.measured), c.backend.grippers), action["state"])
        elif c.state.phase != "moving" or c.state.plan is not parent or c.clock() >= action["splice"]["start_at"]:
            raise ValueError("Desktop trajectory parent changed or handoff deadline missed")

    def schedule_continuous(self):
        c=self.owner
        if not self.continuous() or self.braking or self.pending is not None or self.latest_prediction is None:return
        if self.validation_task is not None and not self.validation_task.done():return
        if c.operation is not None and not c.operation.done():return
        if c.state.phase == 'moving':
            delay=max(.75,self.planning_latency*1.5+.25)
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
            if age<0 or age>=TASK_OBSERVATION_TIMEOUT-TASK_OBSERVATION_RESERVE-2.:raise ValueError('Prediction no longer has enough observation lifetime')
            requested=dict(action,observation_budget=dict(version=1,age_seconds=age,force_prefix=False))
            if desktop is not None:
                request, request_text, payload, parent, began = desktop
                requested = request["action"]
                self.require_desktop_parent(parent, requested)
            elif c.state.phase=='moving':
                parent=c.state.plan
                delay=max(.75,self.planning_latency*1.5+.25)
                handoff=now+delay
                if handoff+STOP_TIME>=c.state.started+parent['duration']:
                    raise ValueError('Next prediction missed the validated handoff horizon')
                q,v,a=sample(parent,handoff-c.state.started)
                requested['splice']=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),start_at=handoff,
                    parent_plan_id=parent['id'],handoff_delay=delay,elapsed=handoff-observed['seen'])
            else:
                c.check_policy_pose(native(np.asarray(c.state.measured),c.backend.grippers),observed['state'])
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
            self.diagnostic('validated',plan_id=plan['id'],seconds=c.clock()-began,worker_seconds=result.get('worker_seconds'),wire_decode_seconds=result.get('wire_decode_seconds'),stages=result.get('timings'))
            self.event('planned',plan=self.public_plan(plan),automatic=True)
        except asyncio.CancelledError:raise
        except Exception as error:
            if self.run and self.run['id']==run_id and c.state.epoch==epoch:
                self.diagnostic('candidate_rejected',reason=str(error))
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
        return TASK_OBSERVATION_TIMEOUT-(self.owner.clock()-self.observation['seen']) if self.observation else 0.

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
                elif self.observation and c.clock()-self.observation['seen']>TASK_OBSERVATION_TIMEOUT:
                    raise ValueError('Observation expired during validation')
                break
            if plan['start_at'] is not None:
                if c.state.phase!='moving' or c.clock()>=plan['start_at']:
                    raise ValueError('Replacement missed its execution deadline')
                self.pending=plan
                self.event('planned',plan=self.public_plan(plan),automatic=True)
            else:
                c.check_policy_pose(native(np.asarray(c.state.measured),c.backend.grippers),plan['native_start'])
                c.state=replace(c.state,phase='ready',plan=plan,reason='Motion preview ready')
                automatic=bool(self.run.get('execution_intent')) or (self.run['mode']=='continuous' and not self.run['preview_first']) or self.run['returning']
                if automatic:self.start(plan,None)
                self.event('planned',plan=self.public_plan(plan),automatic=automatic)
            if desktop is not None:
                self.diagnostic('validated',plan_id=plan['id'],seconds=c.clock()-began,
                                worker_seconds=result.get('worker_seconds'),wire_decode_seconds=result.get('wire_decode_seconds'),
                                stages=result.get('timings'))
        except asyncio.CancelledError:
            raise
        except Exception as error:
            if self.run and self.run['id']==run_id:
                self.pause('Validation failed: '+str(error),failed=True)

    def start(self,plan,message):
        c=self.owner
        self.require_ready()
        if c.clock()>self.run["deadline"]: raise ValueError("Task time limit reached")
        require_binding(plan,self.run)
        check_rows(c.backend.model,[c.state.measured],height_floor(plan))
        if plan.get("table_mode","measured")!=self.run["table_mode"] or plan.get("workspace")!=self.run["workspace"]:
            raise ValueError("Task plan environment changed; start a new task")
        # Authority is separate from model output; continuous/return was granted by task_begin.
        if c.remote_authority.expired(c.state.last_authority):
            raise ValueError("Application movement authority expired")
        observation=self.active_observation if self.continuous() else self.observation
        if observation:
            if c.clock()-observation["seen"]>TASK_OBSERVATION_TIMEOUT: raise ValueError("Observation expired")
            if self.run.get('execution_intent') and TASK_OBSERVATION_TIMEOUT-(c.clock()-observation['seen'])<plan['duration']+TASK_OBSERVATION_RESERVE:
                raise ValueError('Observation has insufficient lifetime for this move; holding. Start again for fresh views')
            c.check_policy_cameras(observation["cameras"],compare_sequence=False)
        c.check_policy_pose(native(np.asarray(c.state.measured),c.backend.grippers),plan["native_start"])
        c.backend.begin_rest_guard(min(6.,getattr(getattr(c.backend,"reset_config",None),"reset_torque_threshold",6.)))
        c.state=replace(c.state,phase="moving",plan=plan,started=c.clock(),reason="Returning to saved start" if self.run["returning"] else "Executing task")
        self.reviewed=False;self.review_started=None
        self.run["preview_first"]=False
        self.run['observation_refreshes']=0

    def pause(self,reason,failed=False):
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
            c.stop(reason)
            c.policy_delivery=dict(kind="task_failed" if failed else "task_paused",run_id=run_id,reason=reason)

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
                check_rows(c.backend.model,[c.state.measured],height_floor(candidate))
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
            c.state=replace(c.state,plan=candidate,started=candidate["start_at"])
            if self.continuous():
                if candidate.get('task_trajectory',{}).get('parent_plan_id')!=plan_parent['id'] or self.pending_observation is None:
                    c.stop('Continuous parent or observation lost before handoff');return
                self.active_observation=self.pending_observation;self.pending_observation=None
                observation=self.active_observation
                if now-observation['seen']+candidate['duration']+TASK_OBSERVATION_RESERVE>30.:
                    c.stop('Continuous successor observation expired before handoff');return
                self.diagnostic('handoff',plan_id=candidate['id'])
            self.event("replaced",plan_id=candidate["id"])
            self.schedule_continuous()
        plan=c.state.plan
        elapsed=now-c.state.started
        q,velocity,_=sample(plan,elapsed)
        arm_target=q[ARM_SLOTS]
        errors=np.abs(np.asarray(c.state.measured)-arm_target)
        if errors.max()>math.radians(2):
            joint=int(np.argmax(errors))
            name=c.backend.model.names[joint]
            measured=math.degrees(c.state.measured[joint])
            target=math.degrees(arm_target[joint])
            error=math.degrees(errors[joint])
            feedback_age=(now-c.state.seen)*1000
            sdk_target=getattr(c.backend,'commanded_target',lambda:None)()
            self.diagnostic('joint_tracking_failure',plan_id=plan['id'],joint=name,joint_index=joint,
                measured_deg=measured,target_deg=target,error_deg=error,
                previous_target_deg=math.degrees(c.target[joint]) if c.target is not None else None,
                sdk_target_deg=math.degrees(sdk_target[joint]) if sdk_target is not None else None,
                target_velocity_deg_s=math.degrees(velocity[ARM_SLOTS[joint]]),
                elapsed_s=elapsed,feedback_age_ms=feedback_age)
            c.stop(f"Task joint tracking error exceeds two degrees: {name} {error:.2f} deg "
                   f"(measured {measured:.2f}, target {target:.2f}; feedback {feedback_age:.1f} ms)")
            return
        if np.max(np.abs(c.backend.grippers-q[GRIP_SLOTS]))>.03:
            c.stop("Task gripper tracking error exceeds native tolerance");return
        c.target=arm_target;c.backend.gripper_target=q[GRIP_SLOTS]
        if elapsed>=plan["duration"]:
            run_id=self.run["id"];returning=self.run["returning"];mode=self.run["mode"]
            stopped=self.braking;reason=self.run.get("stop_reason","")
            failed=self.run.get("stop_failed",False)
            if np.max(np.abs(c.backend.grippers-q[GRIP_SLOTS]))>.03:
                c.stop("Task gripper tracking failed");return
            if self.run.get('execution_intent')=='one_chunk' and not stopped and not returning:
                self.cancel();c.remote_authority.revoke()
                c.target=np.asarray(c.state.measured).copy();c.backend.gripper_target=c.backend.grippers.copy()
                c.state=replace(c.state,phase='holding',plan=None,last_authority=0,reason='Chunk complete; holding')
                c.policy_delivery=dict(kind='task_chunk_complete',run_id=run_id)
                return
            if self.run.get('execution_intent')=='continuous' and not stopped and not returning:
                # The endpoint has zero velocity/acceleration. Retain this explicit
                # run's authority, discard every unused prediction, then observe again.
                self.pending=None
                if self.continuous():
                    self.active_observation=None;self.pending_observation=None
                    self.diagnostic('buffer_underrun',plan_id=plan['id'])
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
