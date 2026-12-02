import asyncio, copy, json, math, sys, tempfile, unittest, uuid
from dataclasses import replace
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"policy"))
from app_planner_fixture import plan
from arm_model import Model, RATE, MAX_VEL, MAX_ACCEL, MAX_TIP_SPEED
from arm_server import ArmController, SimulatedArms
from arm_interlock import Interlock
from native_actions import native, ARM_SLOTS
from preview import Preview
from arm_server import HardwareArms
from unittest.mock import AsyncMock,MagicMock,patch
import types

TABLE=dict(height=.7,near=1.2,far=1.8,right=-.5,left=.5)

def request():
    backend=SimulatedArms()
    state=native(backend.q,[1.,1.])
    actions=np.tile(state,(32,1));actions[:,0]+=.03;actions[:,7]-=.04
    return dict(start=backend.q.tolist(),action=dict(kind="policy",state=state.tolist(),actions=actions.tolist(),
        observation_id=str(uuid.uuid4()),task="Move the empty cup",workspace=dict(TABLE)))

class PolicyPlannerTests(unittest.TestCase):
    def test_native_path_prefix_timing_and_exact_preview_digest(self):
        value=request();result=plan(value,True);path=np.asarray(result["path16"])
        self.assertEqual((61,16),path.shape)
        delta=np.asarray(value["action"]["actions"][0])-path[0]
        np.testing.assert_allclose(path[-1]-path[0],delta*result["prefix_scale"],atol=1e-12)
        np.testing.assert_array_equal(path[:,8:],np.tile(path[0,8:],(61,1)))
        arms=path[:,ARM_SLOTS];velocity=np.diff(arms,axis=0)*RATE
        acceleration=np.diff(np.vstack((np.zeros((1,14)),velocity,np.zeros((1,14)))),axis=0)*RATE
        self.assertLessEqual(np.max(np.abs(velocity)),MAX_VEL+1e-6)
        self.assertLessEqual(np.max(np.abs(acceleration)),MAX_ACCEL+1e-6)
        tips=np.asarray([Model().tips(q) for q in arms])
        self.assertLessEqual(np.linalg.norm(np.diff(tips,axis=0),axis=2).max()*RATE,MAX_TIP_SPEED+1e-6)
        self.assertEqual(61,len(result["links"]));self.assertEqual(64,len(result["digest"]))
        changed=copy.deepcopy(value);changed["action"]["task"]="A different task"
        self.assertNotEqual(result["digest"],plan(changed,True)["digest"])
        self.assertFalse(result["previewed"])

    def test_entire_model_horizon_is_checked_not_only_prefix(self):
        for channel,value in ((0,99),(7,float("nan")),(15,.99),(8,float("nan")),(8,float("inf"))):
            q=request();q["action"]["actions"][-1][channel]=value
            with self.subTest(channel=channel,value=value),self.assertRaises(ValueError): plan(q,True)
        q=request();q["action"]["actions"][0][8]+=.01
        with self.assertRaisesRegex(ValueError,"right arm"):plan(q,True)
        q=request();q["action"]["actions"]=q["action"]["actions"][:31]
        with self.assertRaises(ValueError):plan(q,True)

    def test_model_gripper_endpoints_are_bounded_without_modifying_raw_horizon(self):
        value=request();value['action']['actions'][-1][7]=-.01;value['action']['actions'][-1][15]=1.01
        original=copy.deepcopy(value)
        result=plan(value,True)
        self.assertEqual(original,value)
        self.assertEqual('unit_interval_v1',result['gripper_target_policy'])
        path=np.asarray(result['path16'])
        self.assertTrue(np.all((path[:,[7,15]]>=0)&(path[:,[7,15]]<=1)))

    def test_table_and_changed_measured_state_reject_without_a_plan(self):
        q=request();q["action"]["workspace"]=dict(height=1.5,near=-.5,far=2.,right=-2.,left=2.)
        with self.assertRaisesRegex(ValueError,"table(?:top)? clearance"):plan(q,True)
        q=request();q["start"][0]+=.02
        with self.assertRaisesRegex(ValueError,"pose changed"):plan(q,True)
        for table in (None,{},dict(TABLE,height=float("nan")),dict(TABLE,near=2)):
            q=request();q["action"]["workspace"]=table
            with self.assertRaises(ValueError):plan(q,True)

class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.now=10.;self.preview=Preview(lambda:self.now)
        self.plan=dict(plan(request(),True),id=str(uuid.uuid4()),epoch=1)
        self.preview.load(self.plan)
    def test_entire_playback_and_matching_nonce_are_required(self):
        identity={k:self.plan[k] for k in ("id","digest")}
        receipt=self.preview.begin(identity)
        with self.assertRaises(ValueError):self.preview.complete(dict(identity,**receipt))
        self.now+=.5;self.preview.complete(dict(identity,**receipt))
        self.assertTrue(self.preview.status()["completed"])
        self.preview.load(dict(self.plan,id=str(uuid.uuid4())))
        self.assertFalse(self.preview.status()["completed"])
        with self.assertRaises(ValueError):self.preview.complete(dict(identity,**receipt))
    def test_pause_replay_new_nonce_and_plan_identity(self):
        identity={k:self.plan[k] for k in ("id","digest")}
        old=self.preview.begin(identity);new=self.preview.begin(identity);self.now+=1.
        with self.assertRaises(ValueError):self.preview.complete(dict(identity,**old))
        with self.assertRaises(ValueError):self.preview.begin(dict(identity,digest="b"*64))
        self.preview.complete(dict(identity,**new))
    def test_nonfinite_and_malformed_frames_are_rejected(self):
        for key,bad in (("path16",[[float("nan")]*16]*61),("links",[[[0,0]]*16]*61)):
            with self.assertRaises(ValueError):self.preview.load(dict(self.plan,**{key:bad}))

class PolicyControllerTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory=tempfile.TemporaryDirectory();self.now=100.
        self.interlock=Interlock(Path(self.directory.name)/"session",clock=lambda:self.now)
        self.backend=SimulatedArms();self.controller=ArmController(self.backend,self.interlock,clock=lambda:self.now)
        await self.controller.claim();self.sequence=0;self.refresh()
    def refresh(self):
        self.interlock.publish_snapshot(".base",dict(seen=self.now,mode="parked",stationary=True))
        # Use actual base snapshot contract in stationary checks.
        from arm_interlock import open_base_snapshot
        from adapter import Controller,Simulator
        base=Controller(Simulator(),clock=lambda:self.now);base.interlock=self.interlock;base.tick()
        self.cameras=[]
        for slot in ("overhead","left_arm","right_arm"):
            self.interlock.publish_snapshot(".camera-"+slot,dict(live=True,seen=self.now,source_id=slot,history=[dict(sequence=1,seen=self.now)]))
            self.cameras.append(dict(slot=slot,source_id=slot,sequence=1))
    async def send(self,kind,**extra):
        self.sequence+=1
        return await self.controller.handle(dict(version=1,generation=self.controller.state.generation,epoch=self.controller.state.epoch,sequence=self.sequence,kind=kind,**extra))
    async def ready(self):
        self.assertTrue((await self.send("policy_initialize"))["ok"])
        await self.controller.operation
        self.assertTrue(self.backend.policy_enabled)
        observed=await self.send("policy_observe",cameras=self.cameras)
        self.assertTrue(observed["ok"],observed.get("error"))
        observation=observed["policy"]["observation"]
        actions=np.tile(observation["state"],(32,1));actions[:,0]+=.02;actions[:,7]-=.01
        reviewed=await self.send("policy_review",observation_id=observation["id"],actions=actions.tolist(),task="Move a cup",workspace=TABLE)
        self.assertTrue(reviewed["ok"],reviewed.get("error"))
        await self.controller.operation
        self.assertEqual("ready",self.controller.state.phase,self.controller.state.reason)
        return self.controller.state.plan
    async def asyncTearDown(self):
        await self.controller.release();self.directory.cleanup()
    async def test_missing_preview_and_wrong_digest_cannot_start(self):
        plan=await self.ready();initial=self.backend.q.copy()
        response=await self.send("start",plan_id=plan["id"],digest=plan["digest"],scene_clear=True,age_ms=0,can_move=True)
        self.assertFalse(response["ok"]);self.assertIn("simulator",response["error"])
        np.testing.assert_array_equal(initial,self.backend.q)
        plan=await self.ready()
        response=await self.send("policy_previewed",plan_id=plan["id"],digest="b"*64)
        self.assertFalse(response["ok"])
    async def test_approved_segment_consumes_review_then_holds_for_new_observation(self):
        plan=await self.ready()
        self.assertEqual("Move a cup",plan["task"])
        response=await self.send("policy_previewed",plan_id=plan["id"],digest=plan["digest"])
        self.assertTrue(response["ok"])
        self.assertEqual("ready",self.controller.state.phase)
        self.assertTrue((await self.send("start",plan_id=plan["id"],digest=plan["digest"],scene_clear=True,age_ms=0,can_move=True))["ok"])
        self.assertFalse(self.controller.state.plan["previewed"])
        for index in range(65):
            self.now+=1/RATE;self.refresh()
            await self.controller.read_state()
            response=await self.send("pulse",age_ms=0,can_move=True)
            self.assertTrue(response["ok"],response.get("error"))
        self.assertEqual("holding",self.controller.state.phase,self.controller.state.reason)
        self.assertIsNone(self.controller.state.plan);self.assertIsNone(self.controller.policy_observation)
        self.assertTrue(self.backend.enabled)
        self.assertFalse((await self.send("start",plan_id=plan["id"],digest=plan["digest"],scene_clear=True,age_ms=0,can_move=True))["ok"])
    async def test_restart_camera_expired_observation_and_stop_invalidate_review(self):
        plan=await self.ready()
        self.assertTrue((await self.send("policy_previewed",plan_id=plan["id"],digest=plan["digest"]))["ok"])
        self.interlock.publish_snapshot(".camera-overhead",dict(live=True,seen=self.now,source_id="new",history=[]))
        response=await self.send("start",plan_id=plan["id"],digest=plan["digest"],scene_clear=True,age_ms=0,can_move=True)
        self.assertFalse(response["ok"]);self.assertIn("camera",response["error"])
        self.refresh();plan=await self.ready()
        self.assertTrue((await self.send("stop"))["ok"])
        self.assertIsNone(self.controller.policy_observation)
        self.assertFalse((await self.send("policy_previewed",plan_id=plan["id"],digest=plan["digest"]))["ok"])


    async def test_expired_observation_and_changed_gripper_block_start(self):
        for change in ("expired","gripper"):
            self.refresh();plan=await self.ready()
            self.assertTrue((await self.send("policy_previewed",plan_id=plan["id"],digest=plan["digest"]))["ok"])
            if change=="expired": self.now+=30.01
            else: self.backend.grippers[0]-=.05
            self.refresh();await self.controller.read_state()
            with patch.object(self.backend,"command",AsyncMock()):
                response=await self.send("start",plan_id=plan["id"],digest=plan["digest"],scene_clear=True,age_ms=0,can_move=True)
            self.assertFalse(response["ok"])
            self.assertIn("expired" if change=="expired" else "grippers moved",response["error"])
    async def test_policy_contact_holds_measured_grippers_without_gravity_release(self):
        plan=await self.ready()
        self.assertTrue((await self.send("policy_previewed",plan_id=plan["id"],digest=plan["digest"]))["ok"])
        self.assertTrue((await self.send("start",plan_id=plan["id"],digest=plan["digest"],scene_clear=True,age_ms=0,can_move=True))["ok"])
        self.backend.contact_hold=AsyncMock()
        self.backend.rest_contact=lambda:("left_shoulder",9.)
        self.now+=1/RATE;self.refresh();await self.controller.read_state()
        await self.controller.tick()
        self.backend.contact_hold.assert_not_awaited()
        self.assertIsNotNone(self.controller.state.fault)
        self.assertNotEqual("moving",self.controller.state.phase)
        np.testing.assert_array_equal(self.backend.gripper_target,self.backend.grippers)

class PolicyHardwareBoundaryTests(unittest.IsolatedAsyncioTestCase):
    async def test_policy_handoff_connects_before_explicit_enable(self):
        backend=HardwareArms.__new__(HardwareArms)
        backend.released_arm=None
        backend.gate=asyncio.Lock();backend.enabled=True;backend.feedback_seen={}
        backend.reset_config=types.SimpleNamespace(teleop_max_vel=.1,teleop_max_accel=.2)
        backend.model=types.SimpleNamespace(id="test-model")
        calls=[]
        old=types.SimpleNamespace(disconnect=AsyncMock(side_effect=lambda:calls.append("disconnect")))
        new=types.SimpleNamespace(connect=AsyncMock(side_effect=lambda:calls.append("connect")))
        backend.robot=old
        backend.enable=AsyncMock(side_effect=lambda:calls.append("enable"))
        backend.read=AsyncMock();backend.grippers=np.array([.4,.6])
        ctor=MagicMock(return_value=new)
        recovery=AsyncMock(side_effect=lambda *args:calls.append("reference"))
        with patch.dict(sys.modules,{"almond_axol.robot":types.SimpleNamespace(Axol=ctor)}), patch("wrist_reference.restore",recovery):
            await backend.enable_policy()
        self.assertEqual(["disconnect","connect","reference","enable"],calls)
        recovery.assert_awaited_once_with(new,backend.model)
        self.assertTrue(backend.policy_enabled)
        self.assertNotIn("left_joints",ctor.call_args.kwargs)
        np.testing.assert_array_equal(backend.gripper_target,[.4,.6])
        # A failed reference import leaves the new instance disarmed, with no
        # policy resources inherited from the previous instance.
        backend.robot=old;backend.enable.reset_mock();backend.read.reset_mock()
        with patch.dict(sys.modules,{"almond_axol.robot":types.SimpleNamespace(Axol=ctor)}), patch("wrist_reference.restore",AsyncMock(side_effect=ValueError("reference changed"))):
            with self.assertRaisesRegex(ValueError,"reference changed"):
                await backend.enable_policy()
        self.assertFalse(backend.enabled)
        self.assertFalse(backend.policy_enabled)
        self.assertIsNone(backend.wrist_reference)
        backend.enable.assert_not_awaited()
        backend.read.assert_not_awaited()
    async def test_native_grippers_map_to_both_sdk_channels(self):
        backend=HardwareArms.__new__(HardwareArms)
        backend.released_arm=None
        backend.robot=types.SimpleNamespace(motion_control=AsyncMock())
        backend.policy_enabled=True;backend.gripper_target=np.array([.2,.7])
        q=np.arange(14)/10
        await backend.command(q)
        args=backend.robot.motion_control.call_args.kwargs
        np.testing.assert_allclose(args["left"],[*q[:7],.2])
        np.testing.assert_allclose(args["right"],[*q[7:],.7])

if __name__=="__main__":unittest.main()
