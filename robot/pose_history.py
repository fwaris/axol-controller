"""Bounded interpolation of measured feedback; no motion or freshness authority."""
import numpy as np


class PoseHistoryUnavailable(ValueError):
    def __init__(self, message, code, **timing):
        super().__init__(message)
        self.code=code
        self.timing=timing


def at_exposure(history, seen, max_gap=.1, max_offset=.05):
    if not history:
        raise PoseHistoryUnavailable('Measured pose history unavailable','history_empty',history_count=0)
    before=[sample for sample in history if sample[0]<=seen]
    after=[sample for sample in history if sample[0]>=seen]
    # Feedback packets may be polled out of timestamp order. Pick the nearest
    # actual timestamps, rather than treating insertion order as sensor time.
    if before and after:
        a=max(before,key=lambda sample:sample[0])
        b=min(after,key=lambda sample:sample[0])
        gap=b[0]-a[0]
        if gap>max_gap:
            raise PoseHistoryUnavailable('Pose history gap at camera exposure','history_gap',
                sample_gap_ms=gap*1000,before_exposure_ms=(seen-a[0])*1000,
                after_exposure_ms=(b[0]-seen)*1000,history_count=len(history))
        left,right=np.asarray(a[1]),np.asarray(b[1])
        return left if gap==0 else left+(right-left)*((seen-a[0])/gap)
    nearest=min(history,key=lambda sample:abs(sample[0]-seen))
    distance=abs(nearest[0]-seen)
    if distance>max_offset:
        raise PoseHistoryUnavailable('Camera/pose timestamp mismatch','history_unbracketed',
            nearest_sample_ms=distance*1000,history_count=len(history))
    return np.asarray(nearest[1])
