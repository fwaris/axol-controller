"""Create immutable FK labels and training-only statistics from recorded targets."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re

import numpy as np
import pyarrow.parquet as pq

from policy.cartesian_contract import CONTRACT, FPS, STEPS, TOOLS, identity, pack, relative
from training.fetch_dataset import REVISION
from training.kinematics import ForwardKinematics, NATIVE

CAMERAS = ["observation.images.overhead_left", "observation.images.overhead_right",
           "observation.images.left_arm", "observation.images.right_arm"]


def scene_split(rows, seed=42):
    groups = {}
    for row in rows:
        # Keep A/B variants of the same scripted scene together.
        group = re.sub(r"[A-Z]$", "", row["scene_id"])
        groups.setdefault(group, []).append(int(row["episode_index"]))
    names = sorted(groups)
    rng = np.random.default_rng(seed)
    rng.shuffle(names)
    a, b = int(len(names) * .8), int(len(names) * .9)
    return {split: sorted(ep for name in chosen for ep in groups[name])
            for split, chosen in zip(("train", "validation", "test"),
                                     (names[:a], names[a:b], names[b:]))}


class Moments:
    def __init__(self, width):
        self.count = 0
        self.total = np.zeros(width, dtype=np.float64)
        self.squares = np.zeros(width, dtype=np.float64)

    def add(self, rows):
        values = np.asarray(rows, dtype=np.float64).reshape(-1, len(self.total))
        self.count += len(values)
        self.total += values.sum(axis=0)
        self.squares += np.square(values).sum(axis=0)

    def result(self):
        if not self.count:
            raise ValueError("Empty training split")
        mean = self.total / self.count
        scale = np.sqrt(np.maximum(0, self.squares / self.count - mean ** 2))
        return {"mean": mean.tolist(), "scale": np.maximum(scale, .01).tolist(),
                "count": self.count, "fit_split": "train"}


def convert(source, output, urdf, provenance):
    source, output, urdf = map(Path, (source, output, urdf))
    if output.exists():
        raise ValueError("Use a fresh output directory; converted datasets are immutable")
    if any("onedrive" in str(path).lower() for path in (source, output)):
        raise ValueError("Conversion must use the D: dataset copy")
    info = json.loads((source / "meta/info.json").read_text())
    if info["fps"] != 60:
        raise ValueError("Expected verified 60 Hz source")
    for name in ("action", "observation.state"):
        if info["features"][name]["names"] != list(NATIVE):
            raise ValueError(f"Joint order mismatch: {name}")
    fk = ForwardKinematics(urdf)
    with (source / "meta/episode_scenes.csv").open(newline="") as file:
        split = scene_split(list(csv.DictReader(file)))
    membership = {ep: name for name, ids in split.items() for ep in ids}
    episodes = {}
    for file in sorted((source / "meta/episodes").rglob("*.parquet")):
        table = pq.read_table(file)
        for row in table.select([key for key in table.column_names if not key.startswith("stats/")]).to_pylist():
            episodes[int(row["episode_index"])] = row
    if set(episodes) != set(membership):
        raise ValueError("Scene and episode inventories differ")
    output.mkdir(parents=True)
    (output / "episodes").mkdir()
    moments = {name: Moments(width) for name, width in
               (("state", 20), ("action", 20), ("joint_state", 16), ("joint_action", 16))}
    processed = set()
    report = {"frames": 0, "training_windows": 0, "maximum_timestamp_error": 0.,
              "maximum_fk_roundtrip_error": 0., "source_revision": REVISION,
              "action_source": "action", "conditioning_source": "observation.state",
              "jaw_min": float("inf"), "jaw_max": float("-inf")}
    from policy.cartesian_contract import absolute
    for file in sorted((source / "data").rglob("*.parquet")):
        table = pq.read_table(file, columns=["episode_index", "frame_index", "timestamp", "action", "observation.state"])
        ids = table["episode_index"].to_numpy()
        frames = table["frame_index"].to_numpy()
        times = table["timestamp"].to_numpy()
        native_actions = np.asarray(table["action"].to_pylist(), dtype=np.float64)
        native_states = np.asarray(table["observation.state"].to_pylist(), dtype=np.float64)
        for episode in np.unique(ids):
            episode = int(episode)
            if episode in processed:
                raise ValueError("An episode spans data files; audit chunk boundaries before conversion")
            selected = np.flatnonzero(ids == episode)
            selected = selected[np.argsort(frames[selected])]
            if not np.array_equal(frames[selected], np.arange(episodes[episode]["length"])):
                raise ValueError("Missing or duplicate source frames")
            timestamp = times[selected].astype(np.float64)
            error = float(np.max(np.abs(timestamp - np.arange(len(timestamp)) / 60)))
            if error > .0001:
                raise ValueError("Unexpected recording timestamp convention")
            report["maximum_timestamp_error"] = max(report["maximum_timestamp_error"], error)
            action, state = native_actions[selected], native_states[selected]
            for values in (action, state):
                if not np.isfinite(values).all():
                    raise ValueError("Non-finite source values")
                report["jaw_min"] = min(report["jaw_min"], float(values[:, [7, 15]].min()))
                report["jaw_max"] = max(report["jaw_max"], float(values[:, [7, 15]].max()))
            action_cartesian = pack(fk.poses(action), action[:, [7, 15]])
            state_cartesian = pack(fk.poses(state), state[:, [7, 15]])
            np.savez_compressed(output / "episodes" / f"{episode:06d}.npz",
                                timestamp=timestamp, action=action_cartesian.astype(np.float32),
                                state=state_cartesian.astype(np.float32),
                                joint_action=action.astype(np.float32), joint_state=state.astype(np.float32))
            anchors = np.arange(0, len(state) - STEPS * 4, 4)
            if membership[episode] == "train":
                moments["state"].add(state_cartesian[anchors])
                moments["joint_state"].add(state[anchors])
                for start in range(0, len(anchors), 256):
                    observed = anchors[start:start + 256]
                    indices = observed[:, None] + np.arange(STEPS)[None, :] * 4
                    relative_actions = relative(state_cartesian[observed, None, :], action_cartesian[indices])
                    restored = absolute(state_cartesian[observed, None, :], relative_actions)
                    report["maximum_fk_roundtrip_error"] = max(report["maximum_fk_roundtrip_error"],
                                                               float(np.max(np.abs(restored - action_cartesian[indices]))))
                    moments["action"].add(relative_actions)
                    moments["joint_action"].add(action[indices])
                report["training_windows"] += len(anchors)
            report["frames"] += len(timestamp)
            processed.add(episode)
            if len(processed) % 50 == 0:
                print(json.dumps({"converted_episodes": len(processed), **report}), flush=True)
    if processed != set(episodes):
        raise ValueError("Incomplete numeric source data")
    geometry = json.loads(Path(provenance).read_text())
    if geometry["urdf_sha256"] != fk.sha256:
        raise ValueError("Recording geometry provenance does not match URDF")
    contract = {"representation": CONTRACT, "raw_action_dim": 20, "action_chunk_size": STEPS,
                "fps": FPS, "domain_id": 33, "tool_frames": list(TOOLS),
                "root_frame": "root", "action_frame": "observation_tool_anchored",
                "state_frame": "robot_root_absolute", "rotation": "rot6d_columns",
                "position_unit": "metre", "gripper": "0_closed_1_open",
                "action_start_offset_seconds": 0., "geometry": geometry,
                "source_revision": REVISION,
                "image_preprocessing": "native_mosaic_bicubic_307x192_reflect_320x192_v1",
                "normalization": {name: moment.result() for name, moment in moments.items()}}
    contract["contract_id"] = identity(contract)
    (output / "contract.json").write_text(json.dumps(contract, indent=2, allow_nan=False))
    manifest = {"source_root": str(source.resolve()), "source_revision": REVISION,
                "split": split, "split_seed": 42, "grouping": "scene_id_without_terminal_variant_letter",
                "camera_keys": CAMERAS, "episodes": episodes, "contract_id": contract["contract_id"]}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False))
    (output / "audit.json").write_text(json.dumps({**report, "split_counts": {name: len(ids) for name, ids in split.items()},
                                                   "geometry": geometry}, indent=2, allow_nan=False))
    print(json.dumps({"complete": True, "output": str(output), **report}), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("source", "output", "urdf", "provenance"):
        parser.add_argument("--" + name, required=True)
    args = parser.parse_args()
    convert(args.source, args.output, args.urdf, args.provenance)
