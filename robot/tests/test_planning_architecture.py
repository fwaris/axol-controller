"""Production planning has one authority-free F# route; no local fallback."""
import ast
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import app_motion_bridge
from planning_worker import plan

class PlanningArchitectureTests(unittest.TestCase):
    def test_missing_configuration_fails_before_connecting_or_opening_sdk(self):
        with patch.dict(os.environ,AXOL_APP_PLANNER_PORT='',AXOL_APP_PLANNER_TOKEN=''), \
             patch.object(app_motion_bridge.socket,'create_connection') as connect:
            with self.assertRaisesRegex(ValueError,'unavailable'):plan(dict(start=[0.]*14,action=dict(kind='hold')),True)
            connect.assert_not_called()
    def test_invalid_configuration_has_no_local_route(self):
        for port,token in [('0','a'*64),('65536','a'*64),('12345','invalid')]:
            with self.subTest(port=port),patch.dict(os.environ,AXOL_APP_PLANNER_PORT=port,AXOL_APP_PLANNER_TOKEN=token):
                with self.assertRaisesRegex(ValueError,'unavailable'):plan(dict(start=[0.]*14,action=dict(kind='hold')),True)
    def test_worker_returns_bound_failure_without_a_planning_service(self):
        environment=dict(os.environ,AXOL_APP_PLANNER_PORT='',AXOL_APP_PLANNER_TOKEN='')
        request=dict(request_id='fixture-id',start=[0.]*14,action=dict(kind='hold'))
        result=subprocess.run([sys.executable,str(Path(__file__).parents[1]/'planning_worker.py'),'--simulate'],
            input=json.dumps(request)+'\n',capture_output=True,text=True,env=environment,timeout=10,check=True)
        reply=json.loads(result.stdout)
        self.assertIs(reply['ok'],False)
        self.assertEqual('fixture-id',reply['request_id'])
        self.assertIn('unavailable',reply['error'])
        self.assertNotIn('plan',reply)
    def test_production_modules_do_not_depend_on_removed_planners(self):
        root=Path(__file__).parents[1]
        removed={'arm_planner','preparation_planner','policy_trial','task_planner','task_visualization'}
        for name in removed:self.assertFalse((root/(name+'.py')).exists())
        for path in root.glob('*.py'):
            for node in ast.walk(ast.parse(path.read_text())):
                if isinstance(node,ast.ImportFrom):self.assertNotIn(node.module,removed,str(path))
                elif isinstance(node,ast.Import):
                    for alias in node.names:self.assertNotIn(alias.name,removed,str(path))

if __name__=='__main__':unittest.main()
