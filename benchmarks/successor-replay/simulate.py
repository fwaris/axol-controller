"""Exercise the real solved-joint overlap state machine with a simulated robot clock."""
import asyncio
import json
from pathlib import Path
import sys, unittest
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(root/"robot/tests"),str(root/"robot")]
from test_continuous_executor import ContinuousExecutorTests


class TraceCase(ContinuousExecutorTests):
    async def trace_case(self):
        run=await self.begin(desktop=True,continuous=True,solved=True)
        obs=await self.capture(run)
        self.assertTrue((await self.submit_desktop(run,obs))["ok"])
        await self.c.operation
        parent=self.c.state.plan
        await self.ticks(60)
        # The fixture supplies no HTTP inference delay; retain a small measured
        # duration to exercise the deferred-context RTC path.
        self.c.tasks.run["quic_inference_seconds"]=.05
        nxt=await self.capture(run)
        ref=nxt["committed_reference"]
        self.assertEqual(ref["parent_plan_id"],parent["id"])
        self.assertTrue((await self.submit_desktop(run,nxt))["ok"])
        await self.c.operation
        successor=self.c.tasks.pending
        self.assertIsNotNone(successor)
        self.assertEqual(ref["start_at"],successor["start_at"])
        await self.ticks(int((successor["start_at"]-self.now)*120)+3)
        self.assertEqual(self.c.state.plan["id"],successor["id"])
        for _ in range(120):
            if (self.c.tasks.run.get("solved_progress") or {}).get("consumed_count",0)>0: break
            await self.ticks(5)
        self.assertGreater(self.c.tasks.run["solved_progress"]["consumed_count"],0)
        trace=[dict(e) for e in self.c.tasks.trace if e["kind"] in {"successor_capture","successor_accept","source_progress","handoff","prediction_received"}]
        related=[e for e in trace if e.get("observation_id")==nxt["id"]]
        assert {"successor_capture","successor_accept","source_progress","handoff"} <= {e["kind"] for e in related}
        for e in related: self.assertEqual(e["run_id"],run)
        await self.send("task_pause",run_id=run)
        self.assertFalse((await self.submit_desktop(run,nxt))["ok"])
        out=Path(sys.argv[1]);out.mkdir(exist_ok=False)
        (out/"trace.json").write_text(json.dumps(trace,indent=2))
        (out/"reference.json").write_text(json.dumps(ref,indent=2))
        with (out/"desktop.jsonl").open("w") as log:
            for i,e in enumerate(trace):
                print(json.dumps({"session":run,"entry":{"at":f"{i:06}","event":e["kind"],"category":"robot.trace",
                    "fields":{"generation":nxt["generation"],"details":e}}}),file=log)


if __name__=="__main__":
    result=unittest.TextTestRunner().run(unittest.TestSuite([TraceCase("trace_case")]))
    sys.exit(not result.wasSuccessful())
