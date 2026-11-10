"""Launch a reproducible local experiment with every artifact outside OneDrive."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import shutil
from training.resume import resume_info, preserve_attempt


def environment(root, data):
    root, data = Path(root).resolve(), Path(data).resolve()
    if any("onedrive" in str(path).lower() for path in (root, data)):
        raise ValueError("Use local experiment and data roots outside OneDrive")
    repository = Path(__file__).resolve().parents[1]
    return {**os.environ, "AXOL_MODEL_ROOT": str(root), "AXOL_DATA_ROOT": str(data),
            "WAN_VAE_PATH": str(root / "checkpoints/wan22/Wan2.2_VAE.pth"),
            "BASE_CHECKPOINT_PATH": str(root / "checkpoints/edge-dcp"),
            "IMAGINAIRE_OUTPUT_ROOT": str(root / "outputs"),
            "PYTHONPATH": os.pathsep.join((str(repository), str(root / "framework"))),
            "HF_HOME": str(root / "hf-cache"), "HF_HUB_OFFLINE": "1",
            "TRANSFORMERS_OFFLINE": "1", "WANDB_MODE": "disabled", "PYTHONHASHSEED": "42",
            "OMP_NUM_THREADS": "4", "TOKENIZERS_PARALLELISM": "false",
            "MALLOC_ARENA_MAX": "2"}


def run(args):
    root = Path(args.root).resolve()
    env = environment(root, args.data)
    env.pop("AXOL_START_SAMPLE", None)
    resumed = None
    if args.resume and (args.stage != "train" or not args.name):
        raise ValueError("Resume requires a named training run")
    root.joinpath("logs").mkdir(parents=True, exist_ok=True)
    if args.stage == "base":
        if not (root / "dependencies.json").is_file():
            raise ValueError("Finish staging pinned model dependencies first")
        command = [sys.executable, "-u", "-m", "training.convert_base", "--root", str(root)]
        name = "base-conversion"
    elif args.stage == "diffusers":
        if not args.name:
            raise ValueError("Conversion requires the completed export name")
        source = root / "exports" / args.name
        if not (source / "export.json").is_file() or (source / "model").exists():
            raise ValueError("Use a complete HF export and a fresh Diffusers destination")
        name = args.name + "-diffusers"
        if not (root / "converter-deps/dependency.json").is_file():
            raise ValueError("Stage the isolated Edge-capable converter dependency first")
        env["PYTHONPATH"] = str(root / "converter-deps") + os.pathsep + env["PYTHONPATH"]
        command = [sys.executable, "-u", "-m", "training.convert_diffusers",
                   "--root", str(root), "--export", str(source)]
    elif args.stage == "export":
        if not args.name:
            raise ValueError("Export requires the completed experiment name")
        name = args.name + "-export"
        command = [sys.executable, "-u", "-m", "training.export", "--root", str(root),
                   "--run", str(root / "outputs/axol/cartesian_v1" / args.name),
                   "--iteration", str(args.iteration), "--destination", str(root / "exports" / args.name),
                   "--contract", str(Path(args.data) / "contract.json")]
    else:
        pilot = args.stage == "pilot"
        if not pilot:
            manifest = json.loads(Path(args.data, "manifest.json").read_text())
            source = Path(manifest["source_root"])
            download = json.loads(source.with_name(source.name + "-download.json").read_text())
            if not download.get("video_complete"):
                raise ValueError("Full training requires the complete verified camera dataset")
        env["AXOL_REPRESENTATION"] = args.representation
        if pilot:
            env["AXOL_PILOT_EPISODE"] = str(args.episode)
        else:
            env.pop("AXOL_PILOT_EPISODE", None)
        name = args.name or (args.representation + ("-pilot" if pilot else "-1000"))
        if args.resume:
            resumed = resume_info(root, args.data, name, args.representation)
            env["AXOL_START_SAMPLE"] = str(resumed["iteration"])
        elif (root / "outputs/axol/cartesian_v1" / name).exists() and not args.dry_run:
            raise ValueError("Choose a fresh run name; do not overwrite an experiment")
        command = [sys.executable, "-u", "-m", "torch.distributed.run", "--standalone",
                   "--nproc_per_node=1", "-m", "training.train", "--sft-toml",
                   str(Path(__file__).with_name("cartesian.toml"))]
        if args.dry_run:
            command += ["--dryrun"]
        command += ["--", f"job.name={name}"]
        if resumed:
            # Same-job latest_checkpoint restores optimizer, scheduler and RNG as well.
            command += ["checkpoint.strict_resume=True"]
        if pilot:
            command += ["trainer.max_iter=3", "trainer.logging_iter=1", "checkpoint.save_iter=3",
                        "trainer.run_validation=False", "trainer.run_validation_on_start=False"]
    log = root / "logs" / (name + ".log")
    env["AXOL_METRICS_PATH"] = str(root / "logs" / (name + "-metrics.jsonl"))
    launch = {"command": command, "started": time.time(), "representation": args.representation,
              "data": str(Path(args.data).resolve()), "log": str(log), "hardware_execution": False}
    if resumed:
        launch.update(attempt=resumed["attempt"], resume_iteration=resumed["iteration"],
                      resume_checkpoint=resumed["checkpoint"])
        if not args.dry_run:
            launch["previous_attempt"] = preserve_attempt(root, name, resumed)
        else:
            print(json.dumps(launch), flush=True)
            return 0  # Preflight must not overwrite active logs or resume metadata.
    (root / "logs" / (name + "-launch.json")).write_text(json.dumps(launch, indent=2))
    print(json.dumps(launch), flush=True)
    with log.open("a", buffering=1) as stream:
        process = subprocess.Popen(command, cwd=root / "framework",
                                   env=env, stdout=stream, stderr=subprocess.STDOUT)
        result = process.wait()
    launch.update(finished=time.time(), exit_code=result)
    if result == 0 and args.stage == "diffusers":
        source = root / "exports" / args.name
        contract = source / "axol-action-contract.json"
        if not contract.exists():
            contract = source / "axol-cartesian.json"  # Earlier pilot artifact.
        shutil.copy2(contract, source / "model/axol-action-contract.json")
    (root / "logs" / (name + "-launch.json")).write_text(json.dumps(launch, indent=2))
    print(json.dumps(launch), flush=True)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True)
    parser.add_argument("--data", required=True)
    parser.add_argument("--stage", choices=("base", "pilot", "train", "export", "diffusers"), required=True)
    parser.add_argument("--representation", choices=("cartesian", "joint"), default="cartesian")
    parser.add_argument("--episode", type=int, default=0)
    parser.add_argument("--name")
    parser.add_argument("--iteration", type=int, default=1000)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--resume", action="store_true")
    raise SystemExit(run(parser.parse_args()))
