"""Stage pinned public training dependencies on D: without OneDrive access."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import tarfile
import urllib.request
import hashlib
import zipfile
import subprocess
import os
import sys

from huggingface_hub import HfApi, hf_hub_download
from training.fetch_dataset import matches

FRAMEWORK_REVISION = "0771793ad9d547c7fc3c6ff378a8d2e9b95e5d83"
EDGE_REVISION = "344d602b128d1bbdacb43b08d0a3626f46343e29"
VAE_REVISION = "921dbaf3f1674a56f47e83fb80a34bac8a8f203e"


def stage_converter(root):
    root = Path(root).resolve()
    if "onedrive" in str(root).lower():
        raise ValueError("Converter dependencies must stay outside OneDrive")
    # Keep the validated training venv intact. The export-only dependency tree
    # matches the serving container and is selected through PYTHONPATH.
    with urllib.request.urlopen("https://pypi.org/pypi/pip/25.3/json") as response:
        release = json.load(response)
    wheel = next(item for item in release["urls"] if item["filename"].endswith("py3-none-any.whl"))
    destination = root / "export-installer"
    destination.mkdir(parents=True, exist_ok=True)
    archive = destination / wheel["filename"]
    urllib.request.urlretrieve(wheel["url"], archive)
    if hashlib.sha256(archive.read_bytes()).hexdigest() != wheel["digests"]["sha256"]:
        raise ValueError("Converter wheel hash mismatch")
    with zipfile.ZipFile(archive) as source:
        for member in source.namelist():
            path = Path(member)
            if path.is_absolute() or ".." in path.parts:
                raise ValueError("Invalid converter wheel entry")
        source.extractall(destination)
    target = root / "converter-deps"
    env = {**os.environ, "PYTHONPATH": str(destination)}
    subprocess.run([sys.executable, "-m", "pip", "install", "--target", str(target), "--upgrade",
                    "--report", str(root / "converter-install.json"),
                    "diffusers==0.40.0", "transformers==5.14.1", "huggingface-hub==1.32.0",
                    "numpy==2.2.6"], env=env, check=True)
    (target / "dependency.json").write_text(json.dumps({
        "packages": {"diffusers": "0.40.0", "transformers": "5.14.1", "huggingface-hub": "1.32.0"},
        "installer_sha256": wheel["digests"]["sha256"], "report": str(root / "converter-install.json"),
        "scope": "export only; training environment unchanged"}, indent=2))
    print(f"CONVERTER_DEPENDENCY_READY {target}", flush=True)


def stage(root, resident):
    root, resident = Path(root).resolve(), Path(resident).resolve()
    if "onedrive" in str(root).lower() or "onedrive" in str(resident).lower():
        raise ValueError("Dependency staging must not recall OneDrive files")
    root.mkdir(parents=True, exist_ok=True)
    framework = root / "framework"
    if not framework.exists():
        archive = root / "framework.tar.gz"
        urllib.request.urlretrieve(
            f"https://codeload.github.com/NVIDIA/Cosmos-Framework/tar.gz/{FRAMEWORK_REVISION}", archive)
        with tarfile.open(archive) as source:
            members = source.getmembers()
            prefix = Path(members[0].name).parts[0]
            for member in members:
                parts = Path(member.name).parts
                if parts[0] != prefix or ".." in parts or member.issym() or member.islnk():
                    raise ValueError("Unexpected dependency archive entry")
            source.extractall(root, filter="data")
        (root / prefix).rename(framework)
    edge = root / "checkpoints/Cosmos3-Edge"
    allowed = ("transformer/", "vision_encoder/", "vae/", "text_tokenizer/", "scheduler/")
    info = HfApi().model_info("nvidia/Cosmos3-Edge", revision=EDGE_REVISION, files_metadata=True)
    entries = [entry for entry in info.siblings if entry.rfilename.startswith(allowed)
               or ("/" not in entry.rfilename and entry.rfilename.endswith((".json", ".jinja", ".md")))]

    def obtain(entry):
        target = edge / entry.rfilename
        if matches(target, entry):
            return
        old = resident / entry.rfilename
        if matches(old, entry):
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(old, target)
        else:
            hf_hub_download("nvidia/Cosmos3-Edge", entry.rfilename, revision=EDGE_REVISION,
                            local_dir=edge, force_download=target.exists())
        if not matches(target, entry):
            raise ValueError(f"Base checkpoint hash mismatch: {entry.rfilename}")
        print("Verified base file " + entry.rfilename, flush=True)

    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(obtain, entries))
    vae = hf_hub_download("Wan-AI/Wan2.2-TI2V-5B", "Wan2.2_VAE.pth", revision=VAE_REVISION,
                          local_dir=root / "checkpoints/wan22")
    report = {"framework_revision": FRAMEWORK_REVISION, "edge_revision": EDGE_REVISION,
              "vae_revision": VAE_REVISION, "framework": str(framework), "edge": str(edge), "vae": vae}
    (root / "dependencies.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True)
    parser.add_argument("--resident")
    parser.add_argument("--converter-only", action="store_true")
    args = parser.parse_args()
    if args.converter_only:
        stage_converter(args.root)
    elif args.resident:
        stage(args.root, args.resident)
    else:
        parser.error("--resident is required for base dependency staging")
