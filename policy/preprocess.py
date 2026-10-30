"""Checkpoint preprocessing, independent of training/dataset dependencies.

Matches Cosmos-Framework 7738e9e7969e30160163b9d7941782fefd6eaa5c:
reflection_pad_to_target and the verified local-v1 JSON prompt contract.
"""
import numpy as np

def prepare(views, task):
    import torch
    import torchvision.transforms.functional as F
    if len(views)!=4 or any(view.shape!=(600,960,3) or view.dtype!=np.uint8 for view in views):
        raise ValueError("Four native RGB views required in head-left, head-right, left-wrist, right-wrist order")
    mosaic=np.vstack((np.hstack(views[:2]),np.hstack(views[2:])))
    frame=torch.from_numpy(mosaic.copy()).permute(2,0,1)
    # Training uses bicubic antialiased tensor resize, rounded content size,
    # then reflection padding at the bottom/right (never a center crop).
    frame=F.resize(frame,[192,307],interpolation=F.InterpolationMode.BICUBIC,antialias=True)
    frame=F.pad(frame,[0,0,13,0],padding_mode="reflect")
    caption="Axol dual-arm robot: "+task.strip()+" View: overhead stereo left/right above left/right wrist cameras. Actions: left seven absolute joints and gripper, then right seven joints and gripper."
    prompt={
        "cinematography":{"framing":"This video contains concatenated views from multiple camera perspectives."},
        "actions":[{"time":"0:00-0:02","description":caption,"idle_frame":"0 out of 33."}],
        "duration":"2s","fps":15.0,"resolution":{"H":192,"W":320},"aspect_ratio":"16,9"}
    return frame.permute(1,2,0).numpy(),prompt,[192.,320.,192.,307.]
