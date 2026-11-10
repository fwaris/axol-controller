"""Validate a same-run resume and preserve all previous attempt diagnostics."""
import json
from pathlib import Path
import re
import shutil


def resume_info(root, data, name, representation):
    root, data = Path(root), Path(data).resolve()
    log_root = root / "logs"
    launch_path = log_root / (name + "-launch.json")
    previous = json.loads(launch_path.read_text())
    if "finished" not in previous or previous.get("exit_code") == 0:
        raise ValueError("Resume requires a finished, failed training attempt")
    if previous.get("representation") != representation or Path(previous["data"]).resolve() != data:
        raise ValueError("Resume must retain the same representation and dataset")
    if not any("training.train" == str(part) for part in previous["command"]):
        raise ValueError("Only a training run can be resumed")
    run = root / "outputs/axol/cartesian_v1" / name
    checkpoints = run / "checkpoints"
    latest = (checkpoints / "latest_checkpoint.txt").read_text().strip()
    if not re.fullmatch(r"iter_\d{9}", latest):
        raise ValueError("Invalid checkpoint identity")
    iteration = int(latest[5:])
    if not 0 < iteration < 1000:
        raise ValueError("Resume checkpoint must be between updates 1 and 999")
    for part in ("model", "optim", "scheduler", "trainer"):
        directory = checkpoints / latest / part
        if not (directory / ".metadata").is_file() or not any(directory.glob("*.distcp")):
            raise ValueError(f"Incomplete resume checkpoint: {part}")
    # Our deterministic data offset is valid only for this audited single-sample setup.
    from omegaconf import OmegaConf
    config = OmegaConf.load(run / "config.yaml")
    if (config.trainer.grad_accum_iter != 1
            or config.dataloader_train.max_samples_per_batch != 1
            or config.dataloader_train.dataloader.batch_size != 1
            or config.dataloader_train.dataloader.num_workers != 0
            or config.dataloader_train.dataloader.datasets.axol.dataset.representation != representation):
        raise ValueError("Unsupported data sampler settings for resume")
    return {"iteration": iteration, "checkpoint": str(checkpoints / latest),
            "attempt": int(previous.get("attempt", 1)) + 1, "previous": previous}


def preserve_attempt(root, name, info):
    logs = Path(root) / "logs"
    archive = logs / "history" / f"{name}-attempt-{info['attempt'] - 1:02d}"
    archive.mkdir(parents=True, exist_ok=False)
    shutil.copy2(Path(root) / "outputs/axol/cartesian_v1" / name / "config.yaml", archive / "config.yaml")
    for suffix in (".log", "-launch.json", "-metrics.jsonl"):
        path = logs / (name + suffix)
        if path.is_file():
            shutil.copy2(path, archive / path.name)
    # Remove the uncheckpointed suffix only from the active curve; keep it in history.
    metrics = archive / (name + "-metrics.jsonl")
    retained = []
    if metrics.exists():
        for line in metrics.read_text().splitlines():
            try:
                item = json.loads(line)
            except json.JSONDecodeError:
                continue
            if (item.get("iteration", float("inf")) < info["iteration"]
                    or (item.get("split") == "validation" and item.get("iteration") == info["iteration"])):
                retained.append(line)
    (logs / (name + "-metrics.jsonl")).write_text("\n".join(retained) + "\n")
    (logs / (name + ".log")).write_text(
        f"Resuming attempt {info['attempt']} from update {info['iteration']}; prior diagnostics: {archive}\n")
    return str(archive)
