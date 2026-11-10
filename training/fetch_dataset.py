"""Fetch the pinned public dataset directly to D:, verifying resident copies.

No OneDrive reads. Metadata and numeric records are fetched before video.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path
import time

from huggingface_hub import HfApi, hf_hub_download

REPOSITORY = "almond-bot/axol_pre_training"
REVISION = "1c4ee3601114cf8e7ffd3ecf1e35ebb56f02ca56"


def matches(path, entry):
    if not path.is_file() or path.stat().st_size != entry.size:
        return False
    if entry.lfs:
        expected, digest = entry.lfs.sha256, hashlib.sha256()
    else:
        expected = entry.blob_id
        digest = hashlib.sha1(f"blob {entry.size}\0".encode())
    with path.open("rb") as source:
        for block in iter(lambda: source.read(8 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest() == expected


def fetch(root, workers=8, numeric_only=False, episode=None):
    root = Path(root).resolve()
    if "onedrive" in str(root).lower():
        raise ValueError("Dataset destination must be outside OneDrive")
    root.mkdir(parents=True, exist_ok=True)
    info = HfApi().dataset_info(REPOSITORY, revision=REVISION, files_metadata=True)
    if info.sha != REVISION:
        raise ValueError("Pinned dataset revision changed")
    entries = list(info.siblings)
    if episode is not None:
        import pyarrow.parquet as pq
        metadata = None
        for path in sorted((root / "meta/episodes").rglob("*.parquet")):
            for row in pq.read_table(path).to_pylist():
                if row["episode_index"] == episode:
                    metadata = row
                    break
            if metadata is not None:
                break
        if metadata is None:
            raise ValueError("Pilot episode metadata not staged")
        names = {f"videos/{key}/chunk-{metadata[f'videos/{key}/chunk_index']:03d}/file-{metadata[f'videos/{key}/file_index']:03d}.mp4"
                 for key in ("observation.images.overhead_left", "observation.images.overhead_right",
                             "observation.images.left_arm", "observation.images.right_arm")}
        entries = [entry for entry in entries if entry.rfilename in names]
        if len(entries) != 4:
            raise ValueError("Pilot camera files not in pinned dataset")
    report = {"repository": REPOSITORY, "revision": REVISION, "verified": 0,
              "downloaded": 0, "bytes": 0, "started": time.time()}

    def obtain(entry):
        relative = Path(entry.rfilename)
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError("Invalid dataset filename")
        target = root / relative
        if matches(target, entry):
            return False, entry.size
        downloaded = hf_hub_download(REPOSITORY, entry.rfilename, repo_type="dataset",
                                     revision=REVISION, local_dir=str(root),
                                     force_download=target.exists())
        if not matches(Path(downloaded), entry):
            raise ValueError(f"Dataset hash mismatch: {entry.rfilename}")
        return True, entry.size

    for phase in ("numeric", "video"):
        if phase == "video" and numeric_only:
            break
        selected = [entry for entry in entries
                    if entry.rfilename.startswith("videos/") == (phase == "video")]
        print(json.dumps({"phase": phase, "files": len(selected)}), flush=True)
        with ThreadPoolExecutor(max_workers=workers) as pool:
            futures = {pool.submit(obtain, entry): entry.rfilename for entry in selected}
            for future in as_completed(futures):
                downloaded, size = future.result()
                report["verified"] += 1
                report["downloaded"] += int(downloaded)
                report["bytes"] += size
                if report["verified"] % 25 == 0:
                    print(json.dumps({**report, "phase": phase}), flush=True)
        report[phase + "_complete"] = True
        suffix = "-download.json" if episode is None else f"-episode-{episode}-download.json"
        (root.parent / (root.name + suffix)).write_text(json.dumps(report, indent=2))
        print(json.dumps({"phase": phase, "complete": True}), flush=True)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True)
    parser.add_argument("--workers", type=int, default=8, choices=range(1, 17))
    parser.add_argument("--numeric-only", action="store_true")
    parser.add_argument("--episode", type=int)
    args = parser.parse_args()
    print(json.dumps(fetch(args.root, args.workers, args.numeric_only, args.episode)), flush=True)
