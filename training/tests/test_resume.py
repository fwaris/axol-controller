import json
from pathlib import Path
import tempfile
import unittest

from training.resume import preserve_attempt, resume_info


class ResumeTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.data = self.root / "data"
        self.name = "joint-control-1000"
        self.logs = self.root / "logs"
        self.logs.mkdir()
        self.run = self.root / "outputs/axol/cartesian_v1" / self.name
        self.checkpoints = self.run / "checkpoints"
        for part in ("model", "optim", "scheduler", "trainer"):
            folder = self.checkpoints / "iter_000000750" / part
            folder.mkdir(parents=True)
            (folder / ".metadata").write_bytes(b"test metadata")
            (folder / "__0_0.distcp").write_bytes(b"test tensor")
        (self.checkpoints / "latest_checkpoint.txt").write_text("iter_000000750")
        self.previous = {"command": ["python", "-m", "training.train"], "representation": "joint",
                         "data": str(self.data), "finished": 1, "exit_code": 1}
        self.launch_path = self.logs / (self.name + "-launch.json")
        self.launch_path.write_text(json.dumps(self.previous))
        (self.run / "config.yaml").write_text("""trainer:
  grad_accum_iter: 1
dataloader_train:
  max_samples_per_batch: 1
  dataloader:
    batch_size: 1
    num_workers: 0
    datasets:
      axol:
        dataset:
          representation: joint
""")

    def test_resume_retains_training_state_and_data_binding(self):
        info = resume_info(self.root, self.data, self.name, "joint")
        self.assertEqual(info["iteration"], 750)
        self.assertEqual(info["attempt"], 2)
        with self.assertRaisesRegex(ValueError, "representation"):
            resume_info(self.root, self.data, self.name, "cartesian")
        with self.assertRaisesRegex(ValueError, "dataset"):
            resume_info(self.root, self.data / "other", self.name, "joint")

    def test_resume_rejects_running_and_successful_attempts(self):
        for previous in ({**self.previous, "exit_code": 0},
                         {key: value for key, value in self.previous.items() if key != "finished"}):
            self.launch_path.write_text(json.dumps(previous))
            with self.assertRaisesRegex(ValueError, "failed training"):
                resume_info(self.root, self.data, self.name, "joint")

    def test_incomplete_optimizer_cannot_resume(self):
        (self.checkpoints / "iter_000000750/optim/.metadata").unlink()
        with self.assertRaisesRegex(ValueError, "optim"):
            resume_info(self.root, self.data, self.name, "joint")

    def test_attempt_history_keeps_discarded_suffix_and_current_curve_is_trimmed(self):
        original = "\n".join(json.dumps({"iteration": step, "split": split}) for step, split in
                             [(740, "train"), (750, "validation"), (750, "train"), (860, "train")])
        metrics = self.logs / (self.name + "-metrics.jsonl")
        metrics.write_text(original)
        (self.logs / (self.name + ".log")).write_text("Original failure")
        info = resume_info(self.root, self.data, self.name, "joint")
        archived = Path(preserve_attempt(self.root, self.name, info))
        self.assertEqual((archived / metrics.name).read_text(), original)
        self.assertEqual(len(metrics.read_text().splitlines()), 2)
        self.assertEqual((archived / (self.name + ".log")).read_text(), "Original failure")
        with self.assertRaises(FileExistsError):
            preserve_attempt(self.root, self.name, info)


if __name__ == "__main__":
    unittest.main()
