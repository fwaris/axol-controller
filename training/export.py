"""Merge a locally trained Axol LoRA checkpoint for the existing vLLM image.

This produces a separately named artifact. It never changes the active server.
"""
import argparse
import gc
import json
from pathlib import Path
import shutil


def export(root, run, iteration, destination, contract_path):
    from cosmos_framework.inference.common.init import init_script
    init_script(env={"COSMOS_DEVICE": "cpu"})
    import torch
    import torch.distributed.checkpoint as dcp
    from torch.distributed.checkpoint.filesystem import FileSystemReader
    from safetensors.torch import save_file
    from cosmos_framework.inference.common.config import deserialize_config_dict
    from cosmos_framework.inference.common.public_model_config import build_public_model_config
    from cosmos_framework.inference.model import Cosmos3OmniConfig
    from policy.cartesian_contract import load_contract, joint_contract
    from training.stage_dependencies import FRAMEWORK_REVISION
    import training.experiment  # Register the recorded Hydra experiment for config loading.

    root, run, destination = map(Path, (root, run, destination))
    if destination.exists() or any("onedrive" in str(path).lower() for path in (root, run, destination)):
        raise ValueError("Export into a new local D: artifact directory")
    contract = load_contract(contract_path)
    launch = json.loads((root / "logs" / (run.name + "-launch.json")).read_text())
    representation = launch["representation"]
    if representation not in ("cartesian", "joint") or launch.get("exit_code") != 0:
        raise ValueError("Export requires a completed matched training run")
    if representation == "joint":
        contract = joint_contract(contract)
    source = run / f"checkpoints/iter_{iteration:09d}/model"
    config = deserialize_config_dict(run / "config.yaml")["model"]
    settings = config["config"]
    if not settings["lora_enabled"] or settings["num_embodiment_domains"] != 34:
        raise ValueError("Expected the pinned Axol LoRA architecture")
    scale = settings["lora_alpha"] / settings["lora_rank"]
    settings["lora_enabled"] = False
    settings["ema"]["enabled"] = False
    settings["vlm_config"]["pretrained_weights"]["checkpoint_format"] = "nemotron_3_dense_vl"
    config["_target_"] = "cosmos_framework.model.generator.omni_mot_model.OmniMoTModel"

    reader = FileSystemReader(source)
    metadata = reader.read_metadata()
    tensors = {name: torch.empty(tuple(value.size), dtype=value.properties.dtype)
               for name, value in metadata.state_dict_metadata.items()
               if hasattr(value, "properties")}
    dcp.load(tensors, storage_reader=reader)
    merged = 0
    for name in list(tensors):
        if not name.endswith(".lora_A.weight"):
            continue
        prefix = name.removesuffix(".lora_A.weight")
        a, b = tensors.pop(name), tensors.pop(prefix + ".lora_B.weight")
        weight = tensors[prefix + ".weight"]
        # FP32 accumulation, one layer at a time; no second full model in RAM.
        tensors[prefix + ".weight"] = (weight.float() + scale * (b.float() @ a.float())).to(weight.dtype)
        merged += 1
    if merged != 112 or any("lora_" in name for name in tensors):
        raise ValueError(f"Unexpected LoRA merge count or remaining keys: {merged}")
    destination.mkdir(parents=True)
    config_path = destination / "hf"
    config_path.mkdir()
    Cosmos3OmniConfig(model=build_public_model_config(config)).save_pretrained(config_path)
    tensors = {"model." + name: value.contiguous() for name, value in tensors.items()}
    save_file(tensors, config_path / "model.safetensors", metadata={"format": "pt"})
    del tensors
    gc.collect()
    base = root / "checkpoints/Cosmos3-Edge"
    for name in ("vision_encoder", "text_tokenizer"):
        shutil.copytree(base / name, config_path / name)
    for path in base.iterdir():
        if path.is_file() and ("token" in path.name or "processor" in path.name or path.suffix == ".jinja"):
            shutil.copy2(path, config_path / path.name)
    (config_path / "checkpoint.json").write_text(json.dumps({
        "policy": {"action_chunk_size": 32, "conditioning_fps": 15., "domain_name": "axol"}}))
    (destination / "axol-action-contract.json").write_text(json.dumps(contract, indent=2))
    (destination / "export.json").write_text(json.dumps({
        "source": str(source), "iteration": iteration, "merged_lora_layers": merged,
        "framework_revision": FRAMEWORK_REVISION, "contract_id": contract["contract_id"],
        "representation": representation,
        "served_model_name": f"axol-{representation}-v1-{contract['contract_id'][:12]}-iter-{iteration}",
        "deployment": "not deployed", "hardware_execution": False}, indent=2))
    print(f"HF_EXPORT_COMPLETE {config_path}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "run", "destination", "contract"):
        parser.add_argument("--" + name, required=True)
    parser.add_argument("--iteration", type=int, required=True)
    args = parser.parse_args()
    export(args.root, args.run, args.iteration, args.destination, args.contract)
