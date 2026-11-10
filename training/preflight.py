"""Audit label/conditioning masks and one real camera window before training."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import torch
from policy.cartesian_contract import absolute, denormalize
from training.dataset import AxolDataset


def audit(root, tokenizer, report_path):
    from cosmos_framework.data.generator.action.utils.transforms import ActionTransformPipeline
    from cosmos_framework.data.generator.processors import build_processor_lazy
    from cosmos_framework.utils.lazy_config import LazyCall as L
    dataset = AxolDataset(root)
    # Choose the first fully staged training episode; never change the train/test split.
    selected = None
    for start, _ in dataset.blocks:
        episode, _ = dataset.windows[start]
        metadata = dataset.episodes[episode]
        paths = [dataset.source / f"videos/{key}/chunk-{metadata[f'videos/{key}/chunk_index']:03d}/file-{metadata[f'videos/{key}/file_index']:03d}.mp4"
                 for key in dataset.manifest["camera_keys"]]
        if all(path.is_file() for path in paths):
            selected = start
            break
    if selected is None:
        raise ValueError("No complete four-camera training episode is staged")
    started = time.perf_counter()
    raw = dataset[selected]
    episode, frame = dataset.windows[selected]
    rows = dataset.numeric(episode)
    state = denormalize(raw["action"][0].numpy(), dataset.contract["normalization"]["state"])
    actions = denormalize(raw["action"][1:].numpy(), dataset.contract["normalization"]["action"])
    np.testing.assert_allclose(state, rows["state"][frame], atol=1e-6)
    np.testing.assert_allclose(absolute(state, actions), rows["action"][frame + np.arange(32) * 4], atol=1e-6)
    transform = ActionTransformPipeline(tokenizer_config=L(build_processor_lazy)(
        tokenizer_type=str(tokenizer), config_variant="hf"), max_action_dim=64,
        cfg_dropout_rate=0., format_prompt_as_json=True)
    item = transform(raw, "256")
    if tuple(item["video"].shape) != (3, 33, 192, 320):
        raise ValueError("Training image layout differs from serving")
    if item["image_size"].tolist() != [192, 320, 192, 307]:
        raise ValueError("Training image padding differs from serving")
    if tuple(item["action"].shape) != (33, 64) or item["raw_action_dim"] != 20:
        raise ValueError("Cartesian action mask must expose exactly 20 of 64 channels")
    if not torch.equal(item["action"][:, :20], raw["action"][:, :20]):
        raise ValueError("Action transform changed normalized labels")
    if not torch.all(item["action"][:, 20:] == 0):
        raise ValueError("Padded channels must be zero")
    report = {"episode": episode, "frame": frame, "seconds": time.perf_counter() - started,
              "contract_id": dataset.contract["contract_id"], "video_shape": list(item["video"].shape),
              "action_shape": list(item["action"].shape), "raw_action_dim": int(item["raw_action_dim"]),
              "prompt": item["ai_caption"],
              "sequence_plan": str(item["sequence_plan"]), "hardware_execution": False}
    Path(report_path).write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True)
    parser.add_argument("--tokenizer", required=True)
    parser.add_argument("--report", required=True)
    args = parser.parse_args()
    torch.set_num_threads(4)
    audit(args.root, args.tokenizer, args.report)
