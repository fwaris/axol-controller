"""Task authority and single replacement slot, owned by the arm transport.

Inference stays on the workstation; trajectory validation stays in the existing
isolated planner process. Stop invalidates run identity and cancels planning.
"""
import asyncio
from collections import deque
from dataclasses import replace
import math
import uuid
import numpy as np
from native_actions import native, ARM_SLOTS, GRIP_SLOTS, task_workspace
from task_trajectory import sample, braking_samples, STOP_TIME

class TaskExecutor:
    def __init__(self, owner):
        self.owner=owner
        self.run=None
        self.pending=None
        self.observation=None
        self.review_started=None
        self.reviewed=False
        self.pose_history=deque(maxlen=240)
        # Read-only image transfer can outlast an execution frame's 500 ms
        # deadline. Retain bounded history separately; execution stays unchanged.
        self.visualization_pose_history=deque(maxlen=2400)
        self.planning_latency=1.
        self.last_camera_check=0.
        self.braking=False
        self.visualization=None
        self.visualization_job=None

    def event(self, kind, **values):
        self.owner.policy_delivery=dict(kind="task_"+kind,run_id=(self.run or {}).get("id"),**values)

    def cancel_visualization(self):
        self.visualization=None
        if self.visualization_job is not None and not self.visualization_job.done():
            self.visualization_job.cancel()
        self.visualization_job=None

    def cancel(self):
        self.cancel_visualization()
        self.run=None; self.pending=None; self.observation=None; self.review_started=None;self.reviewed=False
        self.braking=False
        operation=self.owner.operation
        try: current=asyncio.current_task()
        except RuntimeError: current=None
        if operation is not None and operation is not current and not operation.done() and self.owner.state.phase!="enabling":
            operation.cancel()

    def record(self):
        c=self.owner
        sample=(c.state.seen,native(np.asarray(c.state.measured),c.backend.grippers).copy())
        self.pose_history.append(sample)
        self.visualization_pose_history.append(sample)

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
        if fresh and not c.remote_authority.required: c.state=replace(c.state,last_authority=now)
        if kind=="task_pulse":
            self.check_identity(message)
            if not fresh: raise ValueError("Task application heartbeat expired")
            return
        if kind=="task_capabilities":
            self.event("capabilities",version=1,continuous=True,return_to_start=True,model_led_workspace=True)
            return
        if kind in ("task_begin","task_return"):
            self.require_ready()
            if message.get("source_epoch") != c.state.epoch: raise ValueError("Task start was superseded by Freeze")
            if kind=="task_begin" and not c.policy_initialized:
                raise ValueError("Initialize policy and grippers explicitly before tasks")
            if c.state.phase not in ("holding","ready"):
                raise ValueError("Freeze and wait for holding before starting a task")
            table_mode,table=task_workspace(message,kind)
            run_id=str(uuid.UUID(message["run_id"]))
            limit=message.get("max_seconds",120)
            if type(limit) not in (float,int) or not math.isfinite(limit) or not 1<=limit<=600:
                raise ValueError("Task time limit must be 1–600 seconds")
            mode=message.get("mode","reviewed")
            if mode not in ("reviewed","continuous"): raise ValueError("Unsupported task mode")
            if kind=="task_return" and (message.get("model_id")!=c.backend.model.id
                or message.get("simulation") is not c.backend.simulation):
                raise ValueError("Saved start pose identity mismatch")
            if not fresh: raise ValueError("Explicit task start requires fresh application authority")
            c.stop("New explicit task authority; previous motion discarded")
            c.remote_authority.begin(message)
            c.state=replace(c.state,last_authority=now)
            self.run=dict(id=run_id,deadline=now+limit,mode=mode,table_mode=table_mode,workspace=table,
                          task=message.get("task","Return to saved start"),returning=kind=="task_return",preview_first=message.get("preview_first") is True)
            if kind=="task_return":
                action=dict(kind="task_return",run_id=run_id,state=native(np.asarray(c.state.measured),c.backend.grippers).tolist(),
                            target=message["target"],workspace=table)
                c.state=replace(c.state,phase="planning",reason="Planning return to saved start")
                c.operation=asyncio.create_task(self.plan(action))
                self.event("begun")
            else: self.event("begun")
            return
        self.check_identity(message)
        if kind=="task_observe":
            if self.braking: raise ValueError("Wait for controlled hold")
            cameras=message["cameras"]
            c.check_policy_cameras(cameras)
            sources={camera["slot"]:camera["source_id"] for camera in cameras}
            previous=self.run.get("camera_sources")
            if previous is not None and previous!=sources: raise ValueError("Camera source changed during the run")
            self.run["camera_sources"]=sources
            await c.read_state()
            times=[]
            for camera in cameras:
                health=c.interlock.read_snapshot(".camera-"+camera["slot"])
                times.append(next(x["seen"] for x in health["history"] if x["sequence"]==camera["sequence"]))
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
                generation=c.state.generation,model_id=c.backend.model.id)
            self.event("observation",observation=self.observation)
        elif kind=="task_predict":
            obs=self.observation
            if not obs or obs.get("consumed") or message.get("observation_id")!=obs["id"] or now-obs["seen"]>30:
                raise ValueError("Expired or superseded task observation")
            c.check_policy_cameras(obs["cameras"],compare_sequence=False)
            if c.operation is not None and not c.operation.done():
                raise ValueError("Only one task validation may be in flight")
            action=dict(kind="task_policy",run_id=self.run["id"],state=obs["state"],actions=message["actions"],
                        observation_id=obs["id"],workspace=self.run["workspace"],table_mode=self.run["table_mode"],supervised=True,latency_budget=message["latency_budget"]+self.planning_latency)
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
            history=list(self.visualization_pose_history)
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
            action=dict(kind="task_visualization",state=obs["state"],actions=actions)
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
        return dict(kind="task_feedback",run_id=self.run["id"],links=links,
                    state=native(q,c.backend.grippers).tolist())

    def public_plan(self,plan):
        # The renderer needs 10 Hz FK and joints, not the 120 Hz motor buffer.
        return {**{k:v for k,v in plan.items() if k not in ("path","path16","velocity16","acceleration16")},
                "preview16":plan["path16"][::12]+([] if (len(plan["path16"])-1)%12==0 else [plan["path16"][-1]])}

    async def plan(self,action):
        c=self.owner;run_id=action["run_id"];epoch=c.state.epoch;began=c.clock()
        try:
            result=await c.planning_session.request(dict(start=list(c.state.measured),action=action))
            if not self.run or self.run["id"]!=run_id or c.state.epoch!=epoch: return
            if not result["ok"]: raise ValueError(result["error"])
            self.planning_latency=max(.05,c.clock()-began)
            self.require_ready()
            plan=dict(result["plan"],id=str(uuid.uuid4()),epoch=epoch)
            if plan["model_id"]!=c.backend.model.id or plan["run_id"]!=run_id:
                raise ValueError("Task planner identity mismatch")
            if plan.get("table_mode","measured")!=self.run["table_mode"] or plan.get("workspace")!=self.run["workspace"]:
                raise ValueError("Task planner environment binding mismatch")
            if self.observation and c.clock()-self.observation["seen"]>30: raise ValueError("Observation expired during validation")
            if plan["start_at"] is not None:
                if c.state.phase!="moving" or c.clock()>=plan["start_at"]:
                    raise ValueError("Replacement missed its execution deadline")
                self.pending=plan
                self.event("planned",plan=self.public_plan(plan),automatic=True)
            else:
                c.check_policy_pose(native(np.asarray(c.state.measured),c.backend.grippers),plan["native_start"])
                c.state=replace(c.state,phase="ready",plan=plan,reason="Motion preview ready")
                automatic=(self.run["mode"]=="continuous" and not self.run["preview_first"]) or self.run["returning"]
                if automatic: self.start(plan,None)
                self.event("planned",plan=self.public_plan(plan),automatic=automatic)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            if self.run and self.run["id"]==run_id:
                self.pause("Validation failed: "+str(error),failed=True)

    def start(self,plan,message):
        c=self.owner
        self.require_ready()
        if c.clock()>self.run["deadline"]: raise ValueError("Task time limit reached")
        if plan.get("table_mode","measured")!=self.run["table_mode"] or plan.get("workspace")!=self.run["workspace"]:
            raise ValueError("Task plan environment changed; start a new task")
        # Authority is separate from model output; continuous/return was granted by task_begin.
        if c.remote_authority.expired(c.state.last_authority):
            raise ValueError("Application movement authority expired")
        if self.observation:
            if c.clock()-self.observation["seen"]>30: raise ValueError("Observation expired")
            c.check_policy_cameras(self.observation["cameras"],compare_sequence=False)
        c.check_policy_pose(native(np.asarray(c.state.measured),c.backend.grippers),plan["native_start"])
        c.backend.begin_rest_guard(min(6.,getattr(getattr(c.backend,"reset_config",None),"reset_torque_threshold",6.)))
        c.state=replace(c.state,phase="moving",plan=plan,started=c.clock(),reason="Returning to saved start" if self.run["returning"] else "Executing task")
        self.reviewed=False;self.review_started=None
        self.run["preview_first"]=False

    def pause(self,reason,failed=False):
        c=self.owner
        if not self.run: return
        run_id=self.run["id"]
        self.pending=None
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
        if self.observation and now-self.observation["seen"]>30 and not self.braking:
            self.pause("Observation age exceeded; acquire fresh views before Resume",failed=True)
        if self.observation and now-self.last_camera_check>=.1:
            self.last_camera_check=now
            try: c.check_policy_cameras(self.observation["cameras"],compare_sequence=False)
            except ValueError as error:
                c.stop(str(error));return
        if self.pending and now>=self.pending["start_at"] and not self.braking:
            candidate=self.pending;self.pending=None
            expected,_,_=sample(c.state.plan,candidate["start_at"]-c.state.started)
            if np.max(np.abs(expected-np.asarray(candidate["native_start"])))>1e-5:
                c.stop("Replacement start no longer matches current motion");return
            c.state=replace(c.state,plan=candidate,started=candidate["start_at"])
            self.event("replaced",plan_id=candidate["id"])
        plan=c.state.plan
        q,_,_=sample(plan,now-c.state.started)
        if np.max(np.abs(np.asarray(c.state.measured)-q[ARM_SLOTS]))>math.radians(2):
            c.stop("Task joint tracking error exceeds two degrees");return
        if np.max(np.abs(c.backend.grippers-q[GRIP_SLOTS]))>.03:
            c.stop("Task gripper tracking error exceeds native tolerance");return
        c.target=q[ARM_SLOTS];c.backend.gripper_target=q[GRIP_SLOTS]
        if now-c.state.started>=plan["duration"]:
            run_id=self.run["id"];returning=self.run["returning"];mode=self.run["mode"]
            stopped=self.braking;reason=self.run.get("stop_reason","")
            failed=self.run.get("stop_failed",False)
            if np.max(np.abs(c.backend.grippers-q[GRIP_SLOTS]))>.03:
                c.stop("Task gripper tracking failed");return
            if stopped or returning or mode=="continuous":
                c.stop(reason or ("At start · stopped" if returning else "Next inference missed the motion horizon"))
                c.policy_delivery=dict(kind="task_returned" if returning and not stopped else "task_failed" if failed or not stopped else "task_paused",
                    run_id=run_id,reason=reason or ("At start · stopped" if returning else "Next inference missed the motion horizon"))
            else:
                c.state=replace(c.state,phase="holding",plan=None,reason="Reviewed motion complete")
                self.observation=None
                self.event("segment_complete")
