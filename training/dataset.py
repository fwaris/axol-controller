"""Image-conditioned Cartesian chunks; FK labels are precomputed, never IK."""
from functools import lru_cache
from contextlib import ExitStack, closing
import json
import os
from pathlib import Path

import av
import numpy as np
import torch
from torch.utils.data import Dataset
from torchvision.transforms import functional as vision

from policy.cartesian_contract import load_contract, normalize, relative

CARTESIAN_DESCRIPTION = "Actions: left tool position, orientation and gripper, then right tool position, orientation and gripper; poses relative to each observed tool frame."
JOINT_DESCRIPTION = "Actions: left seven absolute joints and gripper, then right seven joints and gripper."


def balanced_indices(blocks, seed=42, split="train", start_sample=0, shard=0, shards=1):
    """Replay the exact sampler position without decoding discarded windows."""
    if start_sample < 0 or shards < 1 or not 0 <= shard < shards or not blocks:
        raise ValueError("Invalid balanced sampler position")
    if start_sample and shards != 1:
        raise ValueError("Checkpoint sample offsets currently require one data shard")
    per_epoch = len(blocks) if split == "train" else min(16, len(blocks))
    epoch, offset = divmod(start_sample, per_epoch)
    while True:
        random = np.random.default_rng(seed + (epoch if split == "train" else 0))
        selections = [start + int(random.integers(length)) for start, length in blocks]
        order = random.permutation(len(selections))[:per_epoch]
        for block in order[offset:][shard::shards]:
            yield selections[int(block)]
        offset = 0
        epoch += 1


def caption(instruction, representation):
    description = CARTESIAN_DESCRIPTION if representation == "cartesian" else JOINT_DESCRIPTION
    return ("Axol dual-arm robot: " + instruction.strip()
            + " View: overhead stereo left/right above left/right wrist cameras. " + description)


class AxolDataset(Dataset):
    def __init__(self, root, split="train", representation="cartesian", episode=None):
        self.root = Path(root)
        self.manifest = json.loads((self.root / "manifest.json").read_text())
        self.contract = load_contract(self.root / "contract.json")
        self.source = Path(self.manifest["source_root"])
        if representation not in ("cartesian", "joint"):
            raise ValueError("Unknown policy representation")
        self.representation = representation
        wanted = self.manifest["split"][split]
        if episode is not None:
            if episode not in wanted:
                raise ValueError("Pilot episode must belong to the requested split")
            wanted = [episode]
        self.episodes = {ep: self.manifest["episodes"][str(ep)] for ep in wanted}
        self.windows, self.blocks = [], []
        for ep, metadata in sorted(self.episodes.items()):
            start = len(self.windows)
            self.windows.extend((ep, frame) for frame in range(0, metadata["length"] - 128, 4))
            self.blocks.append((start, len(self.windows) - start))
        if not self.windows or any(length <= 0 for _, length in self.blocks):
            raise ValueError("No complete 32-step windows")

    def __len__(self):
        return len(self.windows)

    def get_shuffle_blocks(self):
        return self.blocks

    @lru_cache(maxsize=4)
    def numeric(self, ep):
        with np.load(self.root / "episodes" / f"{ep:06d}.npz") as file:
            return {key: file[key] for key in file.files}

    def action_rows(self, ep, frame):
        rows = self.numeric(ep)
        indices = frame + np.arange(32) * 4
        if self.representation == "cartesian":
            state = rows["state"][frame]
            actions = relative(state, rows["action"][indices])
            stats = self.contract["normalization"]
        else:
            state, actions = rows["joint_state"][frame], rows["joint_action"][indices]
            stats = {name: self.contract["normalization"]["joint_" + name] for name in ("state", "action")}
        return np.concatenate((normalize(state, stats["state"])[None],
                               normalize(actions, stats["action"])), axis=0).astype(np.float32)

    def _video(self, ep, key, timestamps):
        prefix = "videos/" + key
        path = self.source / prefix / f"chunk-{ep[prefix + '/chunk_index']:03d}/file-{ep[prefix + '/file_index']:03d}.mp4"
        requested = timestamps + ep[prefix + "/from_timestamp"]
        with av.open(str(path)) as container:
            stream = container.streams.video[0]
            stream.thread_count = 1
            container.seek(max(0, int((requested[0] - .05) / stream.time_base)), stream=stream, backward=True)
            index = 0
            for frame in container.decode(stream):
                if frame.time is None:
                    continue
                while index < len(requested) and frame.time >= requested[index] - 1 / 120:
                    if abs(frame.time - requested[index]) > 1 / 120 + 1e-4:
                        raise ValueError(f"Camera timestamp mismatch: {key}")
                    pixels = frame.to_ndarray(format="rgb24")
                    if pixels.shape != (600, 960, 3):
                        raise ValueError("Expected native 960 x 600 images")
                    index += 1
                    yield pixels
                if index == len(requested):
                    break
        if index != len(requested):
            raise ValueError(f"Incomplete video window: {path}")

    def __getitem__(self, index):
        ep, frame = self.windows[index]
        metadata = self.episodes[ep]
        rows = self.numeric(ep)
        timestamps = rows["timestamp"][frame + np.arange(33) * 4]
        if not np.allclose(np.diff(timestamps), 1 / 15, atol=1e-5):
            raise ValueError("Nonuniform action/video timestamps")
        video = torch.empty((3, 33, 192, 307), dtype=torch.uint8)
        # Keep one synchronized four-view set, not 132 native RGB arrays (~228 MB).
        # ExitStack closes every decoder even when another view fails or ends early.
        with ExitStack() as stack:
            cameras = [stack.enter_context(closing(self._video(metadata, key, timestamps)))
                       for key in self.manifest["camera_keys"]]
            count = 0
            for step, frames in enumerate(zip(*cameras, strict=True)):
                if step >= 33:
                    raise ValueError("Too many video frames in a training window")
                mosaic = np.concatenate((np.concatenate(frames[:2], axis=1),
                                         np.concatenate(frames[2:], axis=1)), axis=0)
                # Exactly the existing native-size bicubic desktop preprocessing.
                tensor = torch.from_numpy(mosaic).permute(2, 0, 1)
                video[:, step].copy_(vision.resize(tensor, [192, 307],
                                                  interpolation=vision.InterpolationMode.BICUBIC,
                                                  antialias=True))
                count += 1
                del frames, mosaic, tensor
            if count != 33:
                raise ValueError("Incomplete synchronized video window")
        # The official transform adds the same 13 reflection-padded columns and
        # keeps image_size = [192, 320, 192, 307]. No second resize is necessary.
        return {"ai_caption": caption(metadata["tasks"][0], self.representation),
                "video": video,
                "action": torch.from_numpy(self.action_rows(ep, frame)),
                "conditioning_fps": torch.tensor(15, dtype=torch.long),
                "domain_id": torch.tensor(33, dtype=torch.long), "viewpoint": "concat_view",
                "mode": "wam", "idle_frames": torch.tensor(0, dtype=torch.long),
                "episode_index": ep, "source_frame": frame}


def get_dataset(root, tokenizer_config, max_action_dim=64, resolution="256", split="train",
                representation="cartesian", **kwargs):
    from cosmos_framework.data.generator.action.datasets.action_sft_dataset import ActionIterableShuffleDataset, ActionSFTDataset
    from cosmos_framework.data.generator.action.utils.transforms import ActionTransformPipeline
    episode = os.environ.get("AXOL_PILOT_EPISODE") if split == "train" else None
    raw = AxolDataset(root, split=split, representation=representation,
                      episode=int(episode) if episode else None)
    transform = ActionTransformPipeline(tokenizer_config=tokenizer_config, max_action_dim=max_action_dim,
                                        cfg_dropout_rate=0., format_prompt_as_json=True)
    mapped = ActionSFTDataset(raw, transform, resolution)

    class Balanced(ActionIterableShuffleDataset):
        def __iter__(self):
            worker = torch.utils.data.get_worker_info()
            count = worker.num_workers if worker else 1
            shard = self.shard_rank * count + (worker.id if worker else 0)
            shards = self.shard_world_size * count
            resume = int(os.environ.get("AXOL_START_SAMPLE", "0")) if split == "train" else 0
            for index in balanced_indices(raw.blocks, self._seed, split, resume, shard, shards):
                yield self._dataset[index]

    return Balanced(mapped, seed=42)
