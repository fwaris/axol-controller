# Adapted from NVIDIA cosmos_framework/scripts/convert_model_to_dcp.py.
# SPDX-License-Identifier: OpenMDW-1.1
"""Convert pinned pretrained BF16 weights on CPU, without loading a second copy."""
import argparse
from pathlib import Path


def convert(root):
    from cosmos_framework.inference.common.init import init_script
    init_script(env={"COSMOS_DEVICE": "cpu"})
    import torch.distributed.checkpoint as dcp
    from torch.distributed.checkpoint.filesystem import FileSystemWriter
    from torch.distributed.checkpoint.state_dict import get_model_state_dict
    from cosmos_framework.checkpoint.dcp import CustomSavePlanner
    from cosmos_framework.configs.base.defaults.parallelism import ParallelismConfig
    from cosmos_framework.inference.common.public_model_config import build_public_model_config
    from cosmos_framework.inference.args import OmniSetupOverrides
    from cosmos_framework.inference.common.args import CheckpointOverrides
    from cosmos_framework.inference.model import Cosmos3OmniConfig, Cosmos3OmniModel
    root = Path(root)
    source = root / "checkpoints/Cosmos3-Edge"
    output = root / "checkpoints/edge-dcp/model"
    if output.exists():
        raise ValueError("Use an empty destination for base conversion")
    checkpoint = CheckpointOverrides(checkpoint_path=str(source)).build_checkpoint(checkpoints=OmniSetupOverrides.CHECKPOINTS)
    model_config = checkpoint.load_model_config_dict()
    settings = model_config["config"]
    settings["ema"]["enabled"] = False
    settings["tokenizer"]["vae_path"] = str(root / "checkpoints/wan22/Wan2.2_VAE.pth")
    settings["tokenizer"]["bucket_name"] = ""
    settings["tokenizer"]["object_store_credential_path_pretrained"] = ""
    settings["vlm_config"]["tokenizer"] = {
        "_target_": "cosmos_framework.data.generator.processors.build_processor_lazy",
        "tokenizer_type": str(source), "config_variant": "hf"}
    config = Cosmos3OmniConfig(model=build_public_model_config(model_config))
    model = Cosmos3OmniModel.from_pretrained_dcp(source, config=config,
        parallelism_config=ParallelismConfig(enable_inference_mode=True))
    output.mkdir(parents=True)
    dcp.save(state_dict=get_model_state_dict(model.model),
             storage_writer=FileSystemWriter(output, thread_count=1), planner=CustomSavePlanner())
    config.save_pretrained(output)
    print(f"BASE_CONVERSION_COMPLETE {output}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True)
    convert(parser.parse_args().root)
