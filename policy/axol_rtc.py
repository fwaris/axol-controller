"""Opt-in Axol action-prefix guidance for the Cosmos flow scheduler."""
from dataclasses import dataclass
import math

import torch

ACTION_STEPS = 32
NATIVE_CHANNELS = 16


@dataclass(frozen=True)
class RtcPrefix:
    rows: tuple
    committed_steps: int
    max_guidance: float

    @classmethod
    def parse(cls, value):
        if not isinstance(value, dict) or not set(value) <= {
            "version", "reference", "committed_steps", "max_guidance"
        }:
            raise ValueError("Expected an Axol RTC version-1 prefix")
        if type(value.get("version")) is not int or value["version"] != 1:
            raise ValueError("Unsupported Axol RTC prefix version")
        rows = value.get("reference")
        if not isinstance(rows, list) or not 2 <= len(rows) <= ACTION_STEPS:
            raise ValueError("Axol RTC requires 2 to 32 aligned action rows")
        for row in rows:
            if not isinstance(row, list) or len(row) != NATIVE_CHANNELS:
                raise ValueError("Each Axol RTC row requires 16 native channels")
            if any(type(v) not in (int, float) or not -math.tau <= v <= math.tau for v in row):
                raise ValueError("Axol RTC requires finite, bounded action values")
            if not (0 <= row[7] <= 1 and 0 <= row[15] <= 1):
                raise ValueError("Axol RTC jaw references must be in [0, 1]")
        committed = value.get("committed_steps")
        if type(committed) is not int or not 1 <= committed < len(rows):
            raise ValueError("Axol RTC requires committed steps and a following overlap")
        limit = value.get("max_guidance", 5.)
        if type(limit) not in (int, float) or not 0 < limit <= 10:
            raise ValueError("Axol RTC guidance must be greater than 0 and at most 10")
        return cls(tuple(map(tuple, rows)), committed, float(limit))

    def weights(self):
        blend = len(self.rows) - self.committed_steps
        remaining = (i / (blend + 1) for i in range(blend, 0, -1))
        return [1.] * self.committed_steps + [
            weight * math.expm1(weight) / math.expm1(1.) for weight in remaining
        ]


def flow_gain(sigma, maximum):
    # Cosmos runs from noisy sigma=1 toward clean sigma=0.
    if sigma >= 1. or sigma <= 0.:
        return maximum
    return min(maximum, (sigma ** 2 + (1. - sigma) ** 2) / (sigma * (1. - sigma)))


class RtcScheduler:
    """Guide the action slice before each upstream UniPC update."""

    def __init__(self, scheduler, prefix, video_latents, action_latents):
        if (
            type(scheduler).__name__ != "FlowUniPCMultistepScheduler"
            or scheduler.config.prediction_type != "flow_prediction"
            or video_latents.shape[0] != 1
            or action_latents.ndim != 3
            or action_latents.shape[:2] != (1, ACTION_STEPS + 1)
            or action_latents.shape[-1] < NATIVE_CHANNELS
        ):
            raise ValueError("Axol RTC requires the pinned single-sample Cosmos action scheduler")
        self.scheduler = scheduler
        self.video_size = video_latents.numel()
        self.action_shape = action_latents.shape
        self.reference = torch.tensor(prefix.rows, dtype=torch.float32, device=action_latents.device)
        self.weights = torch.tensor(prefix.weights(), dtype=torch.float32, device=action_latents.device)[:, None]
        self.sigmas = scheduler.sigmas.detach().cpu().tolist()
        self.gains = [flow_gain(sigma, prefix.max_guidance) for sigma in self.sigmas]
        self.steps = 0

    def __getattr__(self, name):
        return getattr(self.scheduler, name)

    def step(self, model_output, timestep, sample, **kwargs):
        expected = (1, self.video_size + math.prod(self.action_shape))
        if sample.shape != expected or model_output.shape != expected:
            raise ValueError("Unexpected Cosmos joint packing for Axol RTC")
        index = self.scheduler.step_index
        if index is None:
            index = self.scheduler.index_for_timestep(timestep)
        if not 0 <= index < len(self.sigmas) - 1:
            raise ValueError("Unexpected Cosmos scheduler step for Axol RTC")

        # Row zero is measured state. No guidance is applied to video,
        # row zero, padded channels, or rows beyond the supplied overlap.
        window = (0, slice(1, len(self.reference) + 1), slice(0, NATIVE_CHANNELS))
        latent = sample[:, self.video_size:].reshape(self.action_shape)[window].float()
        guided = model_output.clone()
        velocity = guided[:, self.video_size:].reshape(self.action_shape)[window]
        clean = latent - self.sigmas[index] * velocity.float()
        # Detached-velocity RTC, as in LeRobot. With velocity held fixed,
        # d(clean)/d(latent) is the identity. No backward pass is needed.
        correction = self.gains[index] * self.weights * (self.reference - clean)
        velocity.copy_(velocity.float() - correction)
        result = self.scheduler.step(guided, timestep, sample, **kwargs)
        self.steps += 1
        return result
