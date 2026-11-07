"""Offline preparation regressions. Simulators and numerical geometry only."""
import asyncio
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import uuid
from unittest.mock import patch
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from adapter import Controller,Simulator,Motion
from arm_server import ArmController,SimulatedArms
from arm_interlock import Interlock
from app_planner_fixture import plan as generate
from arm_model import Model, RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED
from preparation_geometry import asset,Envelope,validate_rows,validate_forward_carry

def arms(native):return np.asarray(native[:7]+native[8:15])

class PreparationGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=Model();cls.reference=asset("training_ready_pose.json")
        baseline=arms(cls.reference["baseline_state"])
        nearby=baseline+np.deg2rad([-1,-1,-1,2,.5,-.3,.2,1,1,1,-2,-.5,.3,-.2])
        cls.routes=[]
        for name,start in (("zero",np.zeros(14)),("low",baseline),("nearby",nearby)):
            result=generate(dict(start=start.tolist(),action=dict(kind="preparation_raise",model_id=cls.model.id,request_id=str(uuid.uuid4()))),True)
            cls.routes.append((name,start,result))
    def test_complete_retimed_routes_preserve_limits_heights_and_full_sweep(self):
        for name,start,result in self.routes:
            with self.subTest(start=name):
                path=np.asarray(result["path"]);preview=result["preparation_preview"]
                validate_forward_carry(self.model,path[-1])
                self.assertGreater(result["duration"],0);self.assertLessEqual(result["duration"],600)
                self.assertEqual(33,len(preview["links"]))
                self.assertEqual(14,path.shape[1]) # no jaw targets
                tips=np.asarray(self.model.tips(path[-1]))
                self.assertGreaterEqual(tips[:,2].min(),.67)
                frames=self.model.transforms(path[-1])
                self.assertGreaterEqual(min(frames[s+"_e2"][2,3] for s in ("left","right")),.65)
                self.assertLessEqual(preview["bounds"]["forward"],preview["limits"]["forward"]+1e-7)
                self.assertLessEqual(max(preview["bounds"]["left"],preview["bounds"]["right"]),.98+1e-7)
                self.assertLessEqual(preview["bounds"]["rear"],.88+1e-7)
                velocity=np.diff(path,axis=0)*RATE
                acceleration=np.diff(velocity,axis=0)*RATE
                self.assertLessEqual(np.abs(velocity).max(),MAX_VEL+1e-5)
                self.assertLessEqual(np.abs(acceleration).max(),MAX_ACCEL+1e-4)
                stages=preview["stages"];self.assertLessEqual(max(np.diff([0]+stages)),150)
                for boundary in stages[:-1]:
                    index=round(boundary*RATE)
                    self.assertLess(np.max(np.abs(path[index+1]-path[index])),.0001)
                # Distinct samples throughout the retimed route, not only endpoints.
                minimum=np.asarray(self.model.tips(start))[:,2]
                bounds=validate_rows(self.model,Envelope(self.model),path[::17],preview["limits"],minimum)
                self.assertLessEqual(bounds["forward"],preview["bounds"]["forward"]+1e-7)
    def test_batched_fk_is_identical_and_continuous_clearance_is_conservative(self):
        from preparation_kinematics import transforms,tips,cross_arm_distances
        rng=np.random.default_rng(23)
        q=rng.uniform(self.model.limits[:,0],self.model.limits[:,1],(48,14))
        frames=transforms(self.model,q)
        for i,row in enumerate(q):
            for name,value in self.model.transforms(row).items():np.testing.assert_allclose(frames[name][i],value,atol=1e-12)
        np.testing.assert_allclose(tips(frames),[self.model.tips(row) for row in q],atol=1e-12)
        distances=cross_arm_distances(frames,tips(frames))
        self.assertTrue(np.isfinite(distances).all())
        for index,row in enumerate(q):
            if distances[index]>=.100:self.model.cross_arm_clearance(row)

    def test_batched_task_clearance_matches_original_and_checks_later_blocks(self):
        from preparation_kinematics import check_sampled_cross_arm_path
        rng = np.random.default_rng(23)
        rows = rng.uniform(self.model.limits[:, 0], self.model.limits[:, 1], (192, 14))
        safe, rejected = [], []
        for row in rows:
            try:
                self.model.cross_arm_clearance(row)
                safe.append(row)
            except ValueError:
                rejected.append(row)
        self.assertTrue(safe and rejected)
        check_sampled_cross_arm_path(self.model, np.resize(safe, (513, 14)))
        for row in rejected:
            with self.assertRaisesRegex(ValueError, "Conservative cross-arm clearance violated"):
                check_sampled_cross_arm_path(self.model, row[None, :])
        with self.assertRaisesRegex(ValueError, "Conservative cross-arm clearance violated"):
            check_sampled_cross_arm_path(self.model, np.vstack([np.tile(safe[0], (512, 1)), rejected[0]]))

    def test_unfold_is_fresh_table_aware_and_preserves_recorded_target(self):
        source=self.routes[0][2]["target"]
        table=dict(height=.4,near=.4,far=1.5,right=-.5,left=.5)
        result=generate(dict(start=source,action=dict(kind="preparation_unfold",model_id=self.model.id,workspace=table)),True)
        np.testing.assert_allclose(result["target"],arms(self.reference["native_state"]),atol=1e-12)
        np.testing.assert_allclose(result["start"],source,atol=1e-12)
        self.assertEqual(table,result["preparation_preview"]["workspace"])
        floors=result["preparation_preview"]["minimum_gripper_heights"]
        self.assertEqual({"left_gripper","right_gripper"},set(floors))
        self.assertTrue(all(value>=.01999 for value in floors.values()))
        from preparation_geometry import gripper_bottoms
        for q in np.asarray(result["path"])[::17]:
            for name,low in gripper_bottoms(self.model,Envelope(self.model),q).items():
                self.assertGreaterEqual(low,floors[name]-1e-6)

        with self.assertRaises(ValueError):
            generate(dict(start=source,action=dict(kind="preparation_unfold",model_id=self.model.id,workspace=dict(table,height=1.2,near=-.5,far=2.,right=-2.,left=2.))),True)

    def test_repeated_search_is_deterministic(self):
        name,start,expected=self.routes[0]
        actual=generate(dict(start=start.tolist(),action=dict(kind="preparation_raise",model_id=self.model.id)),True)
        np.testing.assert_array_equal(expected["path"],actual["path"])
        self.assertEqual(expected["preparation_preview"]["bounds"],actual["preparation_preview"]["bounds"])
    def test_infeasible_corridor_and_changed_model_have_no_fallback(self):
        for fields in (dict(side_limit=.2),dict(rear_limit=.1),dict(model_id="f"*64)):
            action=dict(kind="preparation_raise",model_id=self.model.id);action.update(fields)
            with self.assertRaises(ValueError):
                generate(dict(start=[0.]*14,action=action),True)
    def test_front_fold_can_fit_the_previously_infeasible_rear_corridor(self):
        result=generate(dict(start=[0.]*14,action=dict(kind="preparation_raise",model_id=self.model.id,rear_limit=.2)),True)
        validate_forward_carry(self.model,np.asarray(result["target"]))
        self.assertLessEqual(result["preparation_preview"]["bounds"]["rear"],.18+1e-7)

    def test_full_open_gripper_envelope_checks_table_not_just_tip(self):
        q=np.asarray(self.routes[0][2]["target"]);envelope=Envelope(self.model)
        boxes=envelope.boxes_at(q);names=[n for n,_ in envelope.boxes]
        grip=boxes[names.index("left_gripper")]
        low,high=grip.min(0),grip.max(0)
        table=dict(height=float(high[2]),near=float(low[0]),far=float(high[0]),right=float(low[1]),left=float(high[1]))
        with self.assertRaises(ValueError):envelope.check(q,dict(forward=2,side=2,rear=2),table)

class PreparationPositioningTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory=tempfile.TemporaryDirectory();self.addCleanup(self.directory.cleanup)
        self.now=10.
        self.lock=Interlock(str(Path(self.directory.name)/"prep"),lambda:self.now)
        self.base=Controller(Simulator(),lambda:self.now);self.base.interlock=self.lock;self.base.claim();self.base.tick()
        self.backend=SimulatedArms();self.arms=ArmController(self.backend,self.lock,lambda:self.now)
        await self.arms.claim();self.lock.enter();await self.arms.enable()
        self.carry=np.deg2rad([-45,-40,30,140,0,0,0,45,40,-30,-140,0,0,0])
        self.backend.q=self.carry.copy();self.arms.target=self.carry.copy();await self.arms.read_state()
        self.plan_id=str(uuid.uuid4());self.arm_sequence=0;self.base_sequence=0
        self.arms.preparation.engaged=True
        self.arms.preparation.completed(dict(carry_policy="forward_fold_v1",preparation_profile="preparation_raise",target=self.carry.tolist(),model_id=self.backend.model.id,digest="a"*64,id=self.plan_id))
        reply=await self.arm("task_preparation_enter_positioning")
        self.assertTrue(reply["ok"],reply)
        self.binding=self.arms.preparation.binding.copy()
    async def asyncTearDown(self):await self.arms.release()
    async def arm(self,kind,**fields):
        self.arm_sequence+=1
        return await self.arms.handle(dict(carry_policy="forward_fold_v1",version=1,generation=self.arms.state.generation,epoch=self.arms.state.epoch,sequence=self.arm_sequence,kind=kind,**fields))
    async def base_command(self,kind,**fields):
        self.base_sequence+=1
        return await self.base.handle(dict(version=1,generation=self.base.generation,epoch=self.base.epoch,sequence=self.base_sequence,kind=kind,**fields))
    async def fresh(self):
        await self.arms.read_state();await self.arms.tick();self.base.tick()
    async def prepare_arm(self):
        self.assertTrue((await self.base_command("positioning_prepare",**self.binding))["ok"])
        self.assertFalse(self.base.armed)
        self.assertTrue((await self.base_command("positioning_arm",neutral=True,**self.binding))["ok"])
    async def sample(self,deadman=True,forward=.05,**fields):
        return await self.base_command("positioning_sample",deadman=deadman,forward=forward,left=0,counterclockwise=0,input_deadline=self.now+.499,**(self.binding|fields))
    async def park(self):
        result=await self.base_command("stop");self.assertTrue(result["ok"])
        result=await self.arm("task_preparation_exit_positioning",base_generation=self.base.generation,base_epoch=self.base.epoch)
        self.assertTrue(result["ok"],result);return self.arms.preparation
    async def test_entry_cannot_move_and_ordinary_arm_is_locked(self):
        self.assertFalse(self.base.armed);self.assertFalse(self.base.driver.enabled)
        result=await self.base_command("arm",neutral=True)
        self.assertFalse(result["ok"]);self.assertEqual(Motion(),self.base.driver.requested)
    async def test_prepare_and_neutral_arming_are_separate(self):
        self.assertFalse((await self.base_command("positioning_arm",neutral=True,**self.binding))["ok"])
        await self.fresh()
        self.assertTrue((await self.base_command("positioning_prepare",**self.binding))["ok"])
        self.assertFalse((await self.base_command("positioning_arm",neutral=False,**self.binding))["ok"])
        await self.fresh();await self.prepare_arm()
        self.assertEqual(Motion(),self.base.motion)
    async def test_quarter_speed_and_deadman_release_disarm_without_arm_movement(self):
        original=self.backend.q.copy();await self.prepare_arm()
        self.assertTrue((await self.sample())["ok"]);self.base.tick()
        self.assertEqual(Motion(.05,0,0),self.base.driver.requested)
        self.assertTrue((await self.sample(False,0))["ok"])
        self.assertFalse(self.base.armed);self.assertEqual(Motion(),self.base.driver.requested)
        np.testing.assert_array_equal(original,self.backend.q)
        self.assertEqual("positioning",self.arms.state.phase)
    async def test_demand_above_positioning_limit_is_rejected(self):
        await self.prepare_arm();self.assertFalse((await self.sample(forward=.051))["ok"])
        self.assertFalse(self.base.armed)
    async def test_500ms_input_deadline_is_independent_of_fresh_arm_feedback(self):
        await self.prepare_arm();self.assertTrue((await self.sample())["ok"])
        self.now+=.4;await self.fresh();self.assertTrue(self.base.armed)
        self.now+=.101;await self.fresh();self.assertFalse(self.base.armed)
        self.assertEqual(Motion(),self.base.driver.requested)
        self.assertEqual("positioning",self.arms.state.phase)
        self.assertFalse((await self.base_command("positioning_arm",neutral=True,**self.binding))["ok"])
    async def test_local_feedback_timestamp_cannot_be_refreshed_by_publication(self):
        await self.prepare_arm();await self.sample()
        self.now+=.101
        old=self.lock.read_snapshot(".positioning");old["seen"]=self.now
        self.lock.publish_snapshot(".positioning",old)
        self.base.tick();self.assertFalse(self.base.armed)
    async def test_tracking_fault_and_changed_binding_revoke_wheels(self):
        await self.prepare_arm();await self.sample()
        self.backend.q[0]+=math.radians(3)
        await self.fresh();self.assertFalse(self.base.armed)
        self.assertNotEqual("positioning",self.arms.state.phase)
    async def test_bound_plan_identity_is_required(self):
        await self.prepare_arm()
        self.assertFalse((await self.sample(plan_id=str(uuid.uuid4())))["ok"])
        self.assertFalse(self.base.armed)
    async def test_arm_plan_and_gripper_actions_are_rejected_during_positioning(self):
        await self.prepare_arm()
        result=await self.arm("plan",action=dict(kind="saved",target=[0.]*14,model_id=self.backend.model.id))
        self.assertFalse(result["ok"]);self.base.tick();self.assertFalse(self.base.armed)
        np.testing.assert_array_equal(self.carry,self.backend.q)
    async def test_parking_requires_acknowledged_actual_park_and_new_geometry(self):
        await self.prepare_arm();await self.sample();self.base.tick()
        failed=await self.arm("task_preparation_exit_positioning",base_generation=self.base.generation,base_epoch=self.base.epoch)
        self.assertFalse(failed["ok"]);self.assertNotEqual("parked",self.arms.preparation.stage)
    async def test_new_table_confirmation_is_bound_to_parked_frame(self):
        prep=await self.park();self.assertIsNone(prep.geometry)
        # Stationary Stop during text entry does not change the robot/table frame.
        epoch=self.base.epoch;await self.base_command("stop");self.base.tick()
        table=dict(height=.4,near=.6,far=1.2,right=-.5,left=.5);geometry=str(uuid.uuid4())
        reply=await self.arm("task_preparation_confirm_geometry",confirmed=True,geometry_id=geometry,base_generation=self.base.generation,base_epoch=epoch,workspace=table)
        self.assertTrue(reply["ok"],reply);self.assertEqual(table,prep.geometry["workspace"])
        self.assertEqual(0,self.base.frame_epoch)
        await self.arm("task_preparation_forget_geometry")
        self.assertIsNone(prep.geometry)
    async def test_unfold_without_new_geometry_cannot_plan(self):
        prep=await self.park()
        reply=await self.arm("task_preparation_plan_unfold",request_id=str(uuid.uuid4()),base_generation=self.base.generation,base_epoch=self.base.epoch,workspace=dict(height=.4,near=.6,far=1.2,right=-.5,left=.5),geometry_id=str(uuid.uuid4()))
        self.assertFalse(reply["ok"]);self.assertIsNone(self.arms.state.plan)
    async def test_intermediate_waypoint_has_verified_stopped_hold(self):
        prep=self.arms.preparation;prep.motion_started=self.now;prep.motion_stage=0;prep.motion_wait=None
        self.arms.state=replace(self.arms.state,started=self.now-1)
        plan=dict(rate=120,path=[self.carry.tolist()]*241,preparation_preview=dict(stages=[1.,2.]),preparation_binding=dict(base_generation=self.base.generation,base_epoch=self.base.epoch,base_frame_epoch=self.base.frame_epoch))
        self.assertEqual(120,prep.path_index(plan));self.now+=.1;await self.fresh()
        self.assertEqual(120,prep.path_index(plan));self.assertEqual(0,prep.motion_stage)
        self.now+=.11;await self.fresh();self.assertEqual(120,prep.path_index(plan));self.assertEqual(1,prep.motion_stage)
    async def test_disconnect_retains_arm_hold_and_revokes_positioning(self):
        await self.prepare_arm();await self.sample();target=self.backend.q.copy()
        await self.arms.release();self.base.tick()
        self.assertFalse(self.base.armed)
        np.testing.assert_array_equal(target,self.backend.q)

    async def test_cancellation_discards_pending_raise_without_movement(self):
        from unittest.mock import AsyncMock
        await self.park()
        started=asyncio.Event();release=asyncio.Event()
        async def pending(request):
            started.set();await release.wait()
            return dict(ok=True,plan=dict(model_id=self.backend.model.id))
        with patch.object(self.arms.planning_session,"request",new=AsyncMock(side_effect=pending)):
            reply=await self.arm("task_preparation_plan_raise",request_id=str(uuid.uuid4()))
            self.assertTrue(reply["ok"],reply);await started.wait()
            operation=self.arms.operation
            await self.arm("stop")
            await asyncio.gather(operation,return_exceptions=True)
            self.assertIsNone(self.arms.state.plan)
            self.assertEqual("interrupted",self.arms.preparation.stage)
            np.testing.assert_array_equal(self.carry,self.backend.q)

    async def test_stale_completed_worker_response_cannot_replace_current_hold(self):
        from unittest.mock import AsyncMock
        await self.park()
        entered=asyncio.Event();finish=asyncio.Event()
        async def pending(request):
            entered.set();await finish.wait()
            return dict(ok=True,plan=dict(model_id=self.backend.model.id))
        self.arms.state=replace(self.arms.state,phase="planning")
        epoch=self.arms.state.epoch
        with patch.object(self.arms.planning_session,"request",new=AsyncMock(side_effect=pending)):
            task=asyncio.create_task(self.arms.make_plan(dict(kind="preparation_raise"),epoch))
            await entered.wait();self.arms.stop("superseded");finish.set();await task
        self.assertIsNone(self.arms.state.plan)
        self.assertNotEqual(epoch,self.arms.state.epoch)

    async def test_all_positioning_binding_components_are_enforced(self):
        for key in ("token","arm_generation","plan_id","arm_epoch","model_id","pose_digest"):
            changed=self.binding.copy()
            changed[key]=(changed[key]+1 if key=="arm_epoch" else "f"*64 if key in ("model_id","pose_digest") else str(uuid.uuid4()))
            self.assertIsNotNone(self.lock.positioning_error(changed),key)

    async def test_gripper_lift_navigation_and_task_commands_are_blocked(self):
        for kind in ("policy_gripper","lift","navigation_hold","task_begin"):
            if self.arms.state.phase!="positioning":
                await self.fresh()
                self.assertTrue((await self.arm("task_preparation_enter_positioning"))["ok"])
            reply=await self.arm(kind)
            self.assertFalse(reply["ok"])
            self.assertIn("Stop and park positioning",reply["error"])

    async def test_old_adapters_cannot_negotiate_or_fall_back(self):
        old=self.base.status();old.pop("positioning_version");self.lock.publish_base(old)
        reply=await self.arm("task_preparation_plan_raise",request_id=str(uuid.uuid4()))
        self.assertFalse(reply["ok"])
        self.assertIn("matching arm and base adapter",reply["error"])
        self.assertIsNone(self.arms.state.plan)

    async def test_complete_ready_certificate_rejects_changed_pose_at_task_handoff(self):
        prep=await self.park()
        table=dict(height=.4,near=.4,far=1.5,right=-.5,left=.5)
        target=arms(asset("training_ready_pose.json")["native_state"])
        self.backend.q=target.copy();self.arms.target=target.copy();await self.arms.read_state()
        prep.geometry=dict(id=str(uuid.uuid4()),workspace=table,binding=prep.park_frame)
        prep.completed(dict(carry_policy="forward_fold_v1",preparation_profile="preparation_unfold",target=target.tolist(),model_id=self.backend.model.id))
        prep.check_handoff(dict(workspace=table))
        self.backend.q[0]+=.05;await self.arms.read_state()
        with self.assertRaises(ValueError):prep.check_handoff(dict(workspace=table))

    async def test_model_led_task_mode_does_not_relax_preparation_table_handoff(self):
        prep=await self.park()
        table=dict(height=.4,near=.4,far=1.5,right=-.5,left=.5)
        target=arms(asset('training_ready_pose.json')['native_state'])
        self.backend.q=target.copy();self.arms.target=target.copy();await self.arms.read_state()
        prep.geometry=dict(id=str(uuid.uuid4()),workspace=table,binding=prep.park_frame)
        prep.completed(dict(carry_policy='forward_fold_v1',preparation_profile='preparation_unfold',target=target.tolist(),model_id=self.backend.model.id))
        prep.check_handoff(dict(table_mode='model_led',workspace=table))
        with self.assertRaises(ValueError):prep.check_handoff(dict(table_mode='model_led',workspace=None))
        self.assertEqual('interrupted',prep.stage)

    async def test_new_session_cannot_restore_carry_authority(self):
        await self.arms.release();await self.arms.claim()
        self.assertIsNone(self.arms.preparation.carry)
        self.assertIsNone(self.arms.preparation.binding)
        self.assertEqual("idle",self.arms.preparation.stage)

    async def test_gripper_policy_commands_are_blocked_in_parked_preparation(self):
        await self.park()
        before=self.backend.gripper_target.copy()
        reply=await self.arm("policy_grippers",left=0.,right=0.)
        self.assertFalse(reply["ok"])
        self.assertIn("Complete or cancel preparation",reply["error"])
        np.testing.assert_array_equal(before,self.backend.gripper_target)

    async def test_changed_base_epoch_stops_an_active_preparation_segment(self):
        prep=self.arms.preparation
        prep.motion_started=self.now;prep.motion_stage=0;prep.motion_wait=None
        plan=dict(preparation_binding=dict(base_generation=self.base.generation,base_epoch=self.base.epoch,base_frame_epoch=self.base.frame_epoch))
        await self.base_command("stop")
        self.assertIsNone(prep.path_index(plan))
        self.assertEqual("holding",self.arms.state.phase)
        self.assertIn("binding changed",self.arms.state.reason)

    async def test_preview_delivery_survives_other_events_and_is_sent_once(self):
        prep=await self.park()
        packet=dict(carry_policy="forward_fold_v1",preparation_profile="preparation_raise",preparation_preview=dict(carry_policy="forward_fold_v1",duration=2.),id=str(uuid.uuid4()),epoch=self.arms.state.epoch,request_id=str(uuid.uuid4()))
        self.arms.policy_delivery=dict(kind="task_capabilities",version=1)
        prep.planned(packet)
        first=await self.arm("pulse",age_ms=0,can_move=True)
        self.assertEqual("task_capabilities",first["policy"]["kind"])
        second=await self.arm("pulse",age_ms=0,can_move=True)
        self.assertEqual(packet["id"],second["policy"]["plan"]["id"])
        repeated=await self.arm("task_preparation_capabilities")
        self.assertNotIn("plan",repeated["policy"])


    async def test_rear_pose_cannot_receive_carry_certificate(self):
        await self.park()
        left=np.radians([-75,-55,-90,100,0,0,0]);rear=np.r_[left,-left]
        self.backend.q=rear.copy();self.arms.target=rear.copy();await self.arms.read_state()
        self.arms.preparation.completed(dict(carry_policy="forward_fold_v1",preparation_profile="preparation_raise",target=rear.tolist(),model_id=self.backend.model.id,digest="b"*64,id=self.plan_id))
        self.assertIsNone(self.arms.preparation.carry)
        self.assertEqual("interrupted",self.arms.preparation.stage)
        self.assertIn("Forward carry",self.arms.preparation.message)
        self.assertTrue(self.backend.enabled)

    async def test_stale_arrival_cannot_receive_carry_certificate(self):
        await self.park();self.now+=.101
        self.arms.preparation.completed(dict(carry_policy="forward_fold_v1",preparation_profile="preparation_raise",target=self.carry.tolist(),model_id=self.backend.model.id,digest="b"*64,id=self.plan_id))
        self.assertIsNone(self.arms.preparation.carry)
        self.assertEqual("interrupted",self.arms.preparation.stage)

    async def test_policy_mismatch_cannot_arm_positioning(self):
        reply=await self.base_command("positioning_prepare",**(self.binding|dict(carry_policy="rear_fold_v0")))
        self.assertFalse(reply["ok"])
        self.assertFalse(self.base.armed)

    async def test_older_base_cannot_advertise_forward_preparation(self):
        state=self.lock.read_snapshot(".base");state.pop("carry_policy")
        self.lock.publish_snapshot(".base",state)
        self.assertFalse(self.arms.preparation.supported())

    async def test_defaults_reject_positioning_and_stale_scene(self):
        fields=dict(default_pose_policy="compact_defaults_v1",profile="preparation_default_vr",request_id=str(uuid.uuid4()),location="away_from_table",scene_confirmed=True,base_generation=self.base.generation,base_epoch=self.base.epoch)
        self.assertFalse((await self.arm("task_preparation_plan_default",**fields))["ok"])
        self.assertEqual("holding",self.arms.state.phase)
        self.assertTrue((await self.base_command("stop"))["ok"])
        fields["base_epoch"]=self.base.epoch-1
        self.assertFalse((await self.arm("task_preparation_plan_default",**fields))["ok"])
        self.assertNotEqual("moving",self.arms.state.phase)

    async def test_vr_default_arrival_never_grants_task_or_positioning_authority(self):
        await self.park()
        from preparation_geometry import default_pose_target
        target=default_pose_target("preparation_default_vr")
        self.backend.q=target.copy();self.arms.target=target.copy();await self.arms.read_state()
        prep=self.arms.preparation
        prep.completed(dict(default_pose_policy="compact_defaults_v1",carry_policy="forward_fold_v1",preparation_profile="preparation_default_vr",target=target.tolist(),model_id=self.backend.model.id))
        self.assertEqual("default_reached",prep.stage);self.assertIsNone(prep.ready);self.assertIsNone(prep.carry)
        self.assertFalse((await self.arm("task_preparation_enter_positioning"))["ok"])
