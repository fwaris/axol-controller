# Session-owned preparation state. Numerical work runs in the isolated planner.
import asyncio
import math
import uuid
from dataclasses import replace
import numpy as np
from preparation_geometry import CARRY_POLICY, require_carry_policy, validate_forward_carry

class Preparation:
    def __init__(self,controller):
        self.c=controller
        self.stage="idle"
        self.binding=None
        self.carry=None
        self.park=None
        self.geometry=None
        self.park_frame=None
        self.ready=None
        self.last=None
        self.engaged=False
        self.published_active=False
        self.sent_preview=None
        self.preview=None
        self.message="Prepare arms away from the table."
    @property
    def active(self):return self.stage not in ("idle","complete")
    def interrupt(self,reason):
        if self.active:
            self.stage="interrupted";self.message=reason
        self.binding=None
        self.preview=None
        self.c.interlock.publish_snapshot(".positioning",{"phase":"stopped","seen":self.c.clock()})
    def supported(self):
        try:
            base=self.c.interlock.read_snapshot(".base")
            return base.get("positioning_version")==1 and base.get("carry_policy")==CARRY_POLICY and type(base.get("frame_epoch")) is int
        except (OSError,ValueError,KeyError,AttributeError):return False
    def feedback(self,force=False):
        if not self.engaged:return None
        data=dict(kind="task_preparation",default_pose_policy="compact_defaults_v1",carry_policy=CARRY_POLICY,supported=self.supported(),stage=self.stage,message=self.message,carry_available=self.carry is not None)
        if self.binding is not None:data["binding"]=self.binding
        if self.geometry is not None:data["geometry_id"]=self.geometry["id"]
        key=(data["supported"],self.stage,self.message,str(self.binding),self.preview["id"] if self.preview else None,self.geometry["id"] if self.geometry else None)
        if key==self.last and not force:return None
        self.last=key
        if self.preview is not None and self.sent_preview!=self.preview["id"]:
            data["plan"]=self.preview
            self.sent_preview=self.preview["id"]
        return data
    def planned(self,plan):
        require_carry_policy(plan.get("carry_policy"))
        require_carry_policy(plan["preparation_preview"].get("carry_policy"))
        self.stage="review_default" if plan["preparation_profile"].startswith("preparation_default_") else "review_raise" if plan["preparation_profile"]=="preparation_raise" else "review_unfold"
        self.preview=dict(plan["preparation_preview"],id=plan["id"],epoch=plan["epoch"],request_id=plan["request_id"])
        self.message="Review the actual route and clearance envelope, then explicitly Start."
        normalization = plan["preparation_preview"].get("normalization", {})
        corrections = normalization.get("boundary_adjustments", [])
        if corrections:
            details = "; ".join(f"{item['joint']} {item['measured_deg']:.3f} deg to {item['planned_deg']:.3f} deg"
                                for item in corrections)
            changes = normalization.get("tip_height_change_mm", [])
            heights = "/".join(f"{value:+.6f}" for value in changes)
            self.message += f" Encoder-boundary reference: {details}; modeled hand-height interval change L/R {heights} mm."
        # Deliver from the next reply, so another small policy event cannot overwrite the geometry.
    def completed(self,plan):
        try:
            require_carry_policy(plan.get("carry_policy"))
            if plan["preparation_profile"].startswith("preparation_default_"):
                from preparation_geometry import DEFAULT_POSE_POLICY,default_pose_target
                if plan.get("default_pose_policy")!=DEFAULT_POSE_POLICY or not np.allclose(plan["target"],default_pose_target(plan["preparation_profile"], self.c.backend.model.id),atol=1e-10,rtol=0):
                    raise ValueError("Default pose identity changed; hold retained")
            if self.c.state.fault or self.c.clock()-self.c.state.seen>.100 or np.max(np.abs(np.asarray(self.c.state.measured)-plan["target"]))>math.radians(2):
                raise ValueError("Fresh verified preparation arrival required; hold retained")
            if plan["preparation_profile"]=="preparation_raise":
                validate_forward_carry(self.c.backend.model,np.asarray(self.c.state.measured))
        except ValueError as error:
            self.carry=None;self.ready=None
            self.c.stop(str(error));self.failed(str(error))
            return
        if plan["preparation_profile"]=="preparation_raise":
            self.carry=dict(carry_policy=CARRY_POLICY,target=plan["target"],digest=plan["digest"],plan_id=plan["id"],generation=self.c.state.generation,model_id=plan["model_id"])
            self.stage="carry";self.message="Carry pose reached. Enter positioning hold before preparing wheels."
        elif plan["preparation_profile"].startswith("preparation_default_") and (not self.geometry or plan["preparation_profile"]=="preparation_default_vr"):
            self.carry=None;self.ready=None
            self.stage="default_reached";self.message="Default pose reached; arm hold retained."
        else:
            self.ready=dict(target=plan["target"],model_id=plan["model_id"],generation=self.c.state.generation)
            self.stage="complete";self.message="Recorded ready pose reached; base parked. Task Start remains separate."
        self.preview=None
    def failed(self,message):
        self.stage="interrupted";self.message=message;self.preview=None
    def publish(self):
        c=self.c
        if c.state.phase!="positioning" and not self.published_active:return
        self.published_active=c.state.phase=="positioning"
        if c.state.phase=="positioning":
            error=float(np.max(np.abs(np.asarray(c.state.measured)-c.target)))
            if c.state.fault or c.clock()-c.state.seen>.100 or error>math.radians(2):
                c.stop("Positioning hold revoked: stale arms, fault or tracking error above 2 degrees")
        value=dict(self.binding or {},phase=c.state.phase,enabled=c.backend.enabled,seen=c.clock(),feedback_seen=c.state.seen,
                   fault=c.state.fault,error_rad=float(np.max(np.abs(np.asarray(c.state.measured)-c.target))) if c.target is not None else 999)
        c.interlock.publish_snapshot(".positioning",value)
    def path_index(self,plan):
        c=self.c;now=c.clock()
        try:self.check_plan_base(plan)
        except ValueError as error:
            c.stop(str(error));return None
        if now-self.motion_started>600:
            c.stop("Preparation reached its 600-second execution bound");return None
        elapsed=now-c.state.started
        stages=plan["preparation_preview"]["stages"]
        if self.motion_stage<len(stages)-1 and (self.motion_wait is not None or elapsed>=stages[self.motion_stage]):
            boundary=stages[self.motion_stage]
            index=int(round(boundary*plan["rate"]))
            target=np.asarray(plan["path"][index])
            error=float(np.max(np.abs(np.asarray(c.state.measured)-target)))
            if self.motion_wait is None:self.motion_wait=now
            if now-self.motion_wait>5:
                c.stop("Lift-first entry did not achieve measured clearance; inspect locally" if plan.get('pose_retraction') is not None and self.motion_stage==0 else "Preparation intermediate waypoint was not reached; inspect tracking");return None
            cleared=True
            if plan.get('pose_retraction') is not None and self.motion_stage==0:
                from pose_retraction import complete
                cleared=complete(c.backend.model,c.state.measured,plan)
            if error<=math.radians(2) and cleared and now-self.motion_wait>=.2:
                self.motion_stage+=1;self.motion_wait=None
            c.state=replace(c.state,started=now-boundary)
            return index
        completed=int(round(stages[self.motion_stage-1]*plan["rate"])) if self.motion_stage else 0
        return min(max(completed,int(elapsed*plan["rate"])),len(plan["path"])-1)

    def check_plan_base(self,plan):
        base=self.stationary()
        binding=plan.get("preparation_binding")
        if not binding or any(binding.get("base_"+key)!=base.get(key) for key in ("generation","epoch","frame_epoch")):
            raise ValueError("Preparation base session or parked-frame binding changed; plan again")
        return base

    def check_handoff(self,message):
        if self.stage!="complete":return
        c=self.c
        base=self.stationary()
        if (not self.ready or self.ready["generation"]!=c.state.generation or self.ready["model_id"]!=c.backend.model.id
            or c.clock()-c.state.seen>.100 or c.state.fault or not c.backend.enabled
            or np.max(np.abs(np.asarray(c.state.measured)-self.ready["target"]))>math.radians(2)
            or not self.geometry or self.geometry["binding"]!=(base["generation"],base["frame_epoch"])
            or message.get("workspace")!=self.geometry["workspace"]):
            self.stage="interrupted";self.message="Recorded ready pose or table frame changed; prepare again before task Start"
            raise ValueError(self.message)

    def stationary(self):
        error=self.c.interlock.stationary_error()
        if error:raise ValueError(error)
        return self.c.interlock.read_snapshot(".base")
    async def handle(self,message):
        c=self.c;kind=message["kind"]
        self.engaged=True
        if kind=="task_preparation_capabilities":
            c.policy_delivery=self.feedback(True)
            return
        if kind=="task_preparation_cancel":
            c.stop("Preparation cancelled; hold retained")
            self.stage="idle";self.preview=None;self.carry=None;self.park=None;self.geometry=None;self.park_frame=None;self.ready=None
            self.message="Preparation cancelled."
            return
        require_carry_policy(message.get("carry_policy"))
        if not self.supported():raise ValueError("Preparation requires matching arm and base adapter capabilities")
        if c.tasks.run is not None:
            raise ValueError("Finish the task session before preparation")
        if kind=="task_preparation_forget_geometry":
            self.geometry=None
            if self.park is not None:
                c.stop("Table geometry changed; unfold discarded")
                self.stage="parked"
            self.message="Confirm fresh parked-frame table geometry before planning."
            return
        if kind=="task_preparation_confirm_geometry":
            base=self.stationary()
            if self.stage!="parked" or self.park_frame!=(base["generation"],base["frame_epoch"]) or message.get("base_generation")!=base["generation"] or (type(message.get("base_epoch")) is not int or message["base_epoch"]>base["epoch"]) or message.get("confirmed") is not True:
                raise ValueError("Confirm new table geometry only after acknowledged parking in this robot frame")
            from native_actions import workspace
            table=workspace(message.get("workspace"))
            self.park=(base["generation"],base["epoch"])
            self.geometry=dict(id=str(uuid.UUID(message["geometry_id"])),workspace=table,binding=self.park_frame)
            self.message="New parked-frame table geometry confirmed. Plan the unfold explicitly."
            return
        if kind in ("task_preparation_plan_raise","task_preparation_plan_unfold","task_preparation_plan_default"):
            if c.state.phase not in ("holding","ready") or not c.backend.enabled or c.state.fault:
                raise ValueError("Enable arms explicitly and wait for fault-free stationary hold")
            if c.clock()-c.state.seen>.100:raise ValueError("Fresh measured joints required")
            base=self.stationary()
            default=kind.endswith("_default")
            if default:
                from preparation_geometry import DEFAULT_POSE_POLICY, DEFAULT_PROFILES
                if message.get("default_pose_policy")!=DEFAULT_POSE_POLICY or message.get("profile") not in DEFAULT_PROFILES:
                    raise ValueError("Matching compact default-pose support required")
                if message.get("scene_confirmed") is not True or message.get("base_generation")!=base["generation"] or message.get("base_epoch")!=base["epoch"]:
                    raise ValueError("Confirm the workspace in the current stationary robot frame")
                location=message.get("location")
                if location not in ("away_from_table","at_table") or (location=="at_table")!=(message.get("workspace") is not None):
                    raise ValueError("Choose away from table or confirm current table geometry")
            unfold=kind.endswith("_unfold")
            if unfold:
                if self.stage not in ("parked","interrupted","review_unfold","complete") or self.park_frame is None:raise ValueError("Stop and park positioning before unfold")
                if message.get("base_generation")!=base["generation"] or type(message.get("base_epoch")) is not int or message["base_epoch"]>base["epoch"] or self.park_frame!=(base["generation"],base["frame_epoch"]):
                    raise ValueError("Base moved after parking; park and reconfirm table geometry")
                from native_actions import workspace
                table=workspace(message.get("workspace"))
                if not self.geometry or message.get("geometry_id")!=self.geometry["id"] or table!=self.geometry["workspace"] or self.geometry["binding"]!=self.park_frame:
                    raise ValueError("Fresh table confirmation is missing or changed; confirm geometry again")
            else:
                self.carry=None;self.park=None;self.park_frame=None;self.geometry=None;self.ready=None;table=None
            if default:
                from native_actions import workspace
                table=workspace(message["workspace"]) if location=="at_table" else None
                self.park_frame=(base["generation"],base["frame_epoch"])
                self.park=(base["generation"],base["epoch"])
                if table is not None:self.geometry=dict(id=message["request_id"],workspace=table,binding=self.park_frame)
            if unfold:self.park=(base["generation"],base["epoch"])
            c.stop("New preparation plan; previous motion discarded")
            self.stage="planning_default" if default else "planning_unfold" if unfold else "planning_raise";self.preview=None
            action=dict(kind="preparation_unfold" if unfold else "preparation_raise",model_id=c.backend.model.id,request_id=str(uuid.UUID(message["request_id"])),
                        side_limit=1.,rear_limit=.9,carry_policy=CARRY_POLICY)
            action["preparation_binding"]=dict(carry_policy=CARRY_POLICY,base_generation=base["generation"],base_epoch=base["epoch"],base_frame_epoch=base["frame_epoch"],arm_generation=c.state.generation,arm_epoch=c.state.epoch)
            if default:
                action.update(kind=message["profile"],default_pose_policy=DEFAULT_POSE_POLICY)
                action["preparation_binding"].update(default_pose_policy=DEFAULT_POSE_POLICY,location=location)
            if table is not None:
                action["workspace"]=table
                action["preparation_binding"]["geometry_id"]=self.geometry["id"]
            c.state=replace(c.state,phase="planning",plan=None,reason="Planning compact preparation without movement")
            self.message="Planning the complete swept route; numerical warmup may take several minutes."
            c.operation=asyncio.create_task(c.make_plan(action,c.state.epoch))
        elif kind=="task_preparation_start":
            plan=c.state.plan
            if c.state.phase!="ready" or not plan or not plan.get("preparation_profile") or message.get("plan_id")!=plan["id"] or message.get("digest")!=plan["digest"] or message.get("scene_clear") is not True:
                raise ValueError("Review and confirm this exact preparation plan before Start")
            require_carry_policy(plan.get("carry_policy"))
            require_carry_policy(plan.get("preparation_binding",{}).get("carry_policy"))
            age=message.get("age_ms")
            if type(age) not in (int,float) or not math.isfinite(age) or not 0<=age<=100 or message.get("can_move") is not True:
                raise ValueError("Preparation Start requires fresh focused operator authority")
            self.check_plan_base(plan)
            if c.clock()-c.state.seen>.100 or np.max(np.abs(np.asarray(c.state.measured)-plan["start"]))>math.radians(2):
                raise ValueError("Arm start changed; plan again")
            if plan["preparation_profile"]=="preparation_unfold":
                base=self.stationary()
                if self.park!=(base["generation"],base["epoch"]) or not self.geometry or plan["preparation_binding"]["geometry_id"]!=self.geometry["id"]:raise ValueError("Table geometry binding expired")
            if plan["preparation_profile"].startswith("preparation_default_"):
                from preparation_geometry import DEFAULT_POSE_POLICY
                if plan.get("default_pose_policy")!=DEFAULT_POSE_POLICY:raise ValueError("Default pose policy changed")
                if plan.get("rest_contact_threshold") is not None:c.backend.begin_rest_guard(plan["rest_contact_threshold"])
            c.remote_authority.begin(message)
            self.motion_started=c.clock();self.motion_stage=0;self.motion_wait=None
            c.state=replace(c.state,phase="moving",started=c.clock(),last_authority=c.clock(),reason="Executing explicitly reviewed preparation")
            self.stage="moving_default" if plan["preparation_profile"].startswith("preparation_default_") else "raising" if plan["preparation_profile"]=="preparation_raise" else "unfolding"
            self.preview=None
        elif kind=="task_preparation_enter_positioning":
            self.stationary()
            if not self.carry or self.carry.get("carry_policy")!=CARRY_POLICY or self.carry["generation"]!=c.state.generation or self.carry["model_id"]!=c.backend.model.id:
                raise ValueError("Reach the reviewed carry pose in this session first")
            if c.state.phase!="holding" or c.state.fault or getattr(c.backend,"gravity_hold",False) or c.clock()-c.state.seen>.100 or np.max(np.abs(np.asarray(c.state.measured)-self.carry["target"]))>math.radians(2):
                raise ValueError("Fresh verified carry hold required")
            import hashlib
            c.target=np.asarray(c.state.measured).copy()
            validate_forward_carry(c.backend.model,c.target)
            pose_digest=hashlib.sha256(c.backend.model.id.encode()+c.target.astype("<f8").tobytes()).hexdigest()
            c.state=replace(c.state,epoch=c.state.epoch+1,phase="positioning",plan=None,reason="Fixed carry hold; explicit supervised positioning only")
            self.binding=dict(token=str(uuid.uuid4()),arm_generation=c.state.generation,arm_epoch=c.state.epoch,
                              carry_policy=CARRY_POLICY,model_id=c.backend.model.id,pose_digest=pose_digest,plan_id=self.carry["plan_id"])
            self.stage="positioning";self.park=None;self.park_frame=None;self.geometry=None;self.ready=None
            self.message="Prepare wheels, release all keys, then Arm. Shift + drive keys at 25% manual demand."
            self.publish()
        elif kind=="task_preparation_exit_positioning":
            base=self.stationary()
            if c.state.phase!="positioning":raise ValueError("Positioning hold is not active")
            if message.get("base_generation")!=base["generation"] or message.get("base_epoch")!=base["epoch"]:raise ValueError("Parking acknowledgement binding changed")
            self.binding=None
            c.state=replace(c.state,epoch=c.state.epoch+1,phase="holding",plan=None,reason="Base parked; remeasure table geometry before unfold")
            self.stage="parked";self.park=(base["generation"],base["epoch"]);self.park_frame=(base["generation"],base["frame_epoch"]);self.geometry=None
            self.message="Base parked. Confirm fresh table geometry in this robot frame before planning unfold."
            self.publish()
        else:raise ValueError("Unknown preparation command")
