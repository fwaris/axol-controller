import os
import sys
import json
import unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from task_trajectory import sample
from planning_worker import plan as worker_plan
from jetson_cartesian import cartesian_task
import uuid
import numpy as np
from arm_model import Model
from native_actions import native,JOINT_TARGET_POLICY,TASK_EXECUTION_POLICY
from preparation_geometry import default_pose_target
from tip_height import VERSION,MARGIN,GEOMETRY_ID,bind_height
from cartesian_preview import poses

def fixture():
    m=Model()
    q=default_pose_target("preparation_default_table_splayed",m.id)
    frames=m.transforms(q)
    def encode(p):
        return [*p[:3,3],*p[:3,0],*p[:3,1],.5]
    anchor=sum([encode(frames[s+"_gripper"]) for s in ("left","right")],[])
    rows=[]
    for k in range(32):
        t=np.eye(4);t[0,3]=.001*(k+1)/32
        rows.append(encode(t)*2)
    obs=str(uuid.uuid4())
    binding=dict(version=1,representation="axol_cartesian_tools_v1",geometry_id=m.id,observation_id=obs,capture_time_s=17.,contract_id="b"*64,actions=rows,anchor=anchor)
    act=dict(kind="task_policy",cartesian=binding,actions=rows,state=native(q,[.5,.5]).tolist(),observation_id=obs,workspace=None,table_mode="model_led",run_id=str(uuid.uuid4()),operator_token=str(uuid.uuid4()),operator_direct=True,continuity_version=1,cartesian_execution_version=1,cartesian_continuity_version=1,observation_budget=dict(version=1,age_seconds=2.,force_prefix=False),latency_budget=2.,joint_target_policy=JOINT_TARGET_POLICY,task_execution_policy=TASK_EXECUTION_POLICY)
    bind_height(act,dict(minimum_tip_height=.1,tip_height_version=VERSION,gripper_surface_margin=MARGIN,gripper_surface_geometry=GEOMETRY_ID))
    act["tool_targets"]=[encode(left)+encode(right) for left,right in poses(anchor) @ poses(rows)]
    return dict(action=act,start=q.tolist())

class JetsonCartesianTests(unittest.TestCase):
    def setUp(self):
        env=patch.dict(os.environ,AXOL_JETSON_PREVIEW=json.dumps(dict(elbow=.015,velocity=.05,acceleration=.05,tip=.01)),AXOL_JETSON_NAMED_EXECUTION="1")
        env.start()
        self.addCleanup(env.stop)

    def test_recorded_solved_prefix_rejects_right_elbow_below_table(self):
        from jetson_cartesian import solved_task
        record = json.loads(Path(__file__).with_name("solved_right_elbow.json").read_text())
        chunk, state = record["chunk"], record["state"]
        model = Model(Path(__file__).resolve().parents[2] / "training/geometry/axol-runtime-sdk-0.2.37.urdf")
        request = fixture()
        action = request["action"]
        for key in ("cartesian", "tool_targets", "actions"):
            action.pop(key)
        action.update(run_id=chunk["run_id"], observation_id=chunk["observation_id"],
                      state=state, minimum_tip_height=.57, solved_joint_version=1,
                      solved_joint_limits=dict(velocity=.1, acceleration=.2, tip=.02, elbow=.025))
        request["start"] = state[:7] + state[8:15]
        self.assertEqual((32, 29, 29), (chunk["source_count"], chunk["solved_count"], len(chunk["rows"])))
        reversed_order = dict(chunk, joint_order=chunk["joint_order"][::-1])
        with self.assertRaisesRegex(ValueError, "joint order"):
            solved_task(model, None, chunk["profile_id"], request, reversed_order)
        with self.assertRaisesRegex(ValueError, r"right_e1.*0\.5850"):
            solved_task(model, None, chunk["profile_id"], request, chunk)

    def test_sequential_gripper_row_finishes_on_a_servo_tick(self):
        from jetson_cartesian import solved_task
        from sequential_cycle import STRATEGY
        record = json.loads(Path(__file__).with_name("solved_right_elbow.json").read_text())
        model = Model(Path(__file__).resolve().parents[2] / "training/geometry/axol-runtime-sdk-0.2.37.urdf")
        request = fixture()
        action = request["action"]
        for key in ("cartesian", "tool_targets", "actions", "continuity_version"):
            action.pop(key)
        chunk = record["chunk"].copy()
        state = record["state"].copy()
        state[7] = .5
        row = state.copy()
        row[7] += .08123
        chunk.update(rows=[row], solved_count=1)
        action.update(state=state, observation_id=chunk["observation_id"], run_id=chunk["run_id"],
                      execution_strategy=STRATEGY, latency_budget=4., solved_joint_version=1,
                      solved_joint_limits=dict(velocity=.1, acceleration=.2, tip=.02, elbow=.025))
        request["start"] = state[:7] + state[8:15]
        plan = solved_task(model, None, chunk["profile_id"], request, chunk)
        self.assertEqual(len(plan["source_row_samples"]), 1)
        self.assertAlmostEqual(plan["native_target"][7], row[7])
        self.assertLess(plan["endpoint_hold"]["motion_seconds"], action["latency_budget"])

    def test_worker_rejects_raw_policy_targets(self):
        with self.assertRaisesRegex(ValueError,"workstation-cleared"):
            worker_plan(fixture(),True)

    def test_overlap_with_validated_stop(self):
        request=fixture()
        parent=cartesian_task(request,True,json.loads(os.environ["AXOL_JETSON_PREVIEW"]))
        self.assertEqual(parent["planner"],"axol_jetson")
        q,v,a=sample(parent,.2)
        action=request["action"]
        action["splice"]=dict(q=q.tolist(),v=v.tolist(),a=a.tolist(),parent_plan_id=str(uuid.uuid4()),start_at=18.,handoff_delay=.1,elapsed=.2)
        successor=cartesian_task(request,True,json.loads(os.environ["AXOL_JETSON_PREVIEW"]))
        self.assertEqual(successor["task_trajectory"]["parent_plan_id"],action["splice"]["parent_plan_id"])
        for field,expected in zip(("path16","velocity16","acceleration16"),(q,v,a)):
            np.testing.assert_allclose(successor[field][0],expected,rtol=0,atol=1e-10)
        for field in ("velocity16","acceleration16"):
            np.testing.assert_allclose(successor[field][-1],0,rtol=0,atol=1e-10)

    def test_lowering_tools_retimes_with_full_arm_clearance(self):
        from tip_height import arm_surface_lows, gripper_lows
        request=fixture()
        action=request["action"]
        binding=action["cartesian"]
        model=Model()
        frames=model.transforms(np.array(request["start"]))
        low=min(float(value) for _,value in arm_surface_lows(model,frames))
        action["minimum_tip_height"]=low-.025
        descent=min(float(value) for _,value in gripper_lows(model,frames))-low+.022
        for k,row in enumerate(binding["actions"]):
            for i,side in enumerate(("left","right")):
                dz=np.array([0.,0.,-descent*(k+1)/32])
                row[i*10:i*10+3]=(frames[side+"_gripper"][:3,:3].T @ dz).tolist()
        def encode(frame):
            return [*frame[:3,3],*frame[:3,0],*frame[:3,1],.5]
        action["tool_targets"]=[encode(l)+encode(r) for l,r in poses(binding["anchor"]) @ poses(binding["actions"])]
        accepted=cartesian_task(request,True,json.loads(os.environ["AXOL_JETSON_PREVIEW"]))
        self.assertGreater(np.max(accepted["surface_repair"]["hand_lifts"]),.001)

    def test_altered_alignment_is_rejected(self):
        request=fixture()
        request["action"]["tool_targets"][4][0]+=.01
        with self.assertRaisesRegex(ValueError,"differ from"):
            cartesian_task(request,True,json.loads(os.environ["AXOL_JETSON_PREVIEW"]))

    def test_table_above_arms_is_rejected(self):
        request=fixture()
        request["action"]["minimum_tip_height"]=1.4
        with self.assertRaises(ValueError):
            cartesian_task(request,True,json.loads(os.environ["AXOL_JETSON_PREVIEW"]))
