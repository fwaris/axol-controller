"""Convert trained transformer weights and reuse unchanged pinned base assets."""
import argparse
import json
from pathlib import Path
import shutil


def edge_metadata(base, converted):
    """Pinned converter omits runtime dispatch fields; retain published values."""
    if (base.get('backbone_type') != 'cosmos3_edge_nemotron_dense'
            or base.get('temporal_compression_factor') != 4
            or converted.get('hidden_act') != base.get('hidden_act')
            or converted.get('qk_norm_for_text') != base.get('qk_norm_for_text')):
        raise ValueError('Export differs from the published Edge architecture')
    return {**converted, **{key: base[key] for key in ('backbone_type', 'temporal_compression_factor', 'rope_scaling')}}


def repair_metadata(root, export):
    path = Path(export) / 'model/transformer/config.json'
    base = json.loads((Path(root) / 'checkpoints/Cosmos3-Edge/transformer/config.json').read_text())
    path.write_text(json.dumps(edge_metadata(base, json.loads(path.read_text())), indent=2))


def convert(root, export):
    from cosmos_framework.inference.common.init import init_script
    init_script(env={"COSMOS_DEVICE": "cpu"})
    from cosmos_framework.scripts import _convert_model_to_diffusers as converter
    root, export = Path(root), Path(export)
    source, output = export / "hf", export / "model"
    # Some pinned public configurations use nemotron3_* rather than
    # nemotron_3_* aliases. An explicit architecture tag avoids a false Qwen
    # classification in the pinned converter. Never substitute a different model.
    config_path = source / "config.json"
    config = json.loads(config_path.read_text())
    vlm = config["model"]["config"]["vlm_config"]
    target = str(vlm["model_instance"].get("_target", vlm["model_instance"].get("_target_", "")))
    if "nemotron" not in target.lower():
        raise ValueError("Expected the pinned Edge/Nemotron architecture")
    vlm["pretrained_weights"]["checkpoint_format"] = "nemotron_3_dense_vl"
    config_path.write_text(json.dumps(config, indent=2))
    # Fine-tuning changes only transformer LoRA/action heads. Keep the exact
    # published VAE, tokenizer, vision tower and native-flow scheduler metadata.
    # The full-pipeline converter requests an unreleased Edge scheduler; vLLM
    # uses its existing native-flow implementation with these published assets.
    converter.convert_model_to_diffusers(converter.Args(
        checkpoint_path=source, output=str(output / "transformer"), save_pipeline=False,
        include_reasoner=False, skip_vision_encoder=True))
    base = root / "checkpoints/Cosmos3-Edge"
    for name in ("vae", "text_tokenizer", "vision_encoder", "scheduler"):
        shutil.copytree(base / name, output / name)
    for path in base.iterdir():
        if path.is_file() and path.suffix in (".json", ".jinja"):
            shutil.copy2(path, output / path.name)
    public = json.loads((output / "config.json").read_text())
    public["model"] = config["model"]
    public["allow_patterns_overrides"] = ["*/*.safetensors"]
    (output / "config.json").write_text(json.dumps(public, indent=2))
    shutil.copy2(source / "checkpoint.json", output / "checkpoint.json")
    converter._write_diffusers_safetensors_index(output)
    transformer = json.loads((output / "transformer/config.json").read_text())
    if transformer.get("qk_norm_for_text") is not False or transformer.get("hidden_act") != "relu2":
        raise ValueError("Converted model lost the Edge architecture")
    repair_metadata(root, export)
    print(f"DIFFUSERS_EXPORT_COMPLETE {output}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True)
    parser.add_argument("--export", required=True)
    parser.add_argument("--repair-metadata", action='store_true')
    args = parser.parse_args()
    if args.repair_metadata:
        repair_metadata(args.root, args.export)
    else:
        convert(args.root, args.export)
