"""Pinned Cosmos3-Edge LoRA recipe; separate model name for each representation."""
import copy
import json
import os
from pathlib import Path
from hydra.core.config_store import ConfigStore
from cosmos_framework.configs.base.experiment.action.posttrain_config.action_policy_droid_nano import action_policy_droid_nano
from cosmos_framework.configs.base.experiment.sft.models.edge_model_config import EDGE_MODEL_CONFIG
from cosmos_framework.utils.lazy_config import LazyCall as L
from cosmos_framework.data.generator.processors import build_processor_lazy
from cosmos_framework.model.generator.omni_mot_model import OmniMoTModel
from cosmos_framework.utils.callback import Callback
from training.dataset import get_dataset
from training import host_memory
import torch


class HostMemory(Callback):
    def on_before_dataloading(self, iteration=0):
        # Checkpoint serialization can leave large freed CPU allocations resident.
        # Run after the synchronous saver has returned, before decoding more video.
        if iteration % 250 == 0:
            print(json.dumps({"kind": "host_memory_release", "iteration": iteration,
                              **host_memory.release_unused()}), flush=True)


class AxolModel(OmniMoTModel):
    def training_step(self, data_batch, iteration):
        output, loss = super().training_step(data_batch, iteration)
        if iteration % 10 == 0 or iteration < 3:
            self._record_loss("train", iteration, output, loss)
        return output, loss

    def _record_loss(self, split, iteration, output, loss):
        metrics = {"split": split, "iteration": iteration, "loss": float(loss.detach()),
                   "action_loss": float(output["flow_matching_loss_action"].detach()),
                   "peak_cuda_allocated": torch.cuda.max_memory_allocated(),
                   "peak_cuda_reserved": torch.cuda.max_memory_reserved(),
                   **host_memory.snapshot()}
        path = os.environ.get("AXOL_METRICS_PATH")
        if path:
            with open(path, "a") as stream:
                stream.write(json.dumps(metrics, allow_nan=False) + "\n")

    @torch.no_grad()
    def validation_step(self, data_batch, iteration):
        # Fixed noise for matched checkpoints; restore training RNG afterwards.
        with torch.random.fork_rng():
            torch.manual_seed(1741)
            output, loss = super().training_step(data_batch, iteration)
        self._record_loss("validation", iteration, output, loss)
        return output, loss

    def add_lora(self, network, lora_rank, lora_alpha, lora_target_modules):
        network = super().add_lora(network, lora_rank, lora_alpha, lora_target_modules)
        counts = {key: 0 for key in ("action2llm", "llm2action", "action_modality_embed")}
        for name, parameter in network.named_parameters():
            for key in counts:
                if key in name:
                    parameter.requires_grad_(True)
                    counts[key] += parameter.numel()
        if not all(counts.values()):
            raise RuntimeError(f"Missing trainable action heads: {counts}")
        print(f"AXOL_CARTESIAN_TRAINABLE_HEADS {counts}", flush=True)
        return network


config = copy.deepcopy(action_policy_droid_nano)
config.model._target_ = AxolModel
config.model.config = copy.deepcopy(EDGE_MODEL_CONFIG)
config.model.config.num_embodiment_domains = 34
config.model.config.resolution = "256"
config.model.config.tokenizer.encode_exact_durations = [33]
config.model.config.max_num_tokens_after_packing = -1
config.model.config.compile.enabled = False
config.model.config.ema.enabled = False
config.model.config.parallelism.fsdp_master_dtype = "bfloat16"
config.model.config.lora_enabled = True
config.model.config.lora_rank = 8
config.model.config.lora_alpha = 16
config.model.config.lora_target_modules = "q_proj_moe_gen,k_proj_moe_gen,v_proj_moe_gen,o_proj_moe_gen"
config.optimizer.keys_to_select = ["lora_", "action2llm", "llm2action", "action_modality_embed"]
config.checkpoint.keys_to_skip_loading.append("lora_")
config.model.config.vlm_config.tokenizer = L(build_processor_lazy)(
    tokenizer_type=str(Path(os.environ["AXOL_MODEL_ROOT"]) / "checkpoints/Cosmos3-Edge"), config_variant="hf")
config.job.wandb_mode = "disabled"
config.trainer.callbacks.axol_host_memory = L(HostMemory)()
loader = config.dataloader_train
loader.max_samples_per_batch = 1
loader.dataset_name = "axol"
loader.dataloader.batch_size = 1
loader.dataloader.num_workers = 0
loader.dataloader.persistent_workers = False
loader.dataloader.prefetch_factor = None
loader.dataloader.datasets = {"axol": {"ratio": 1, "dataset": L(get_dataset)(
    root="${oc.env:AXOL_DATA_ROOT}", resolution="256", max_action_dim=64,
    representation=os.environ.get("AXOL_REPRESENTATION", "cartesian"),
    tokenizer_config="${model.config.vlm_config.tokenizer}")}}
if os.environ.get("AXOL_PILOT_EPISODE") is None:
    config.dataloader_val = copy.deepcopy(loader)
    config.dataloader_val.dataloader.datasets.axol.dataset.split = "validation"
    config.trainer.run_validation = True
    config.trainer.run_validation_on_start = True
else:
    config.dataloader_val = None
config.trainer.max_val_iter = 16
config.trainer.validation_iter = 100
ConfigStore.instance().store(group="experiment", name="axol_cartesian_edge", node=config, package="_global_")
