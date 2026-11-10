import itertools
import unittest
import weakref

import numpy as np
import torch

from training.dataset import AxolDataset, balanced_indices


class LoaderTests(unittest.TestCase):
    def test_resume_replays_same_samples_across_epoch_boundary(self):
        blocks = [(0, 4), (4, 3), (7, 8)]
        original = list(itertools.islice(balanced_indices(blocks), 21))
        resumed = list(itertools.islice(balanced_indices(blocks, start_sample=5), 16))
        self.assertEqual(original[5:], resumed)
        self.assertEqual(len(set(original[:3])), 3)

    def test_sampler_matches_original_algorithm(self):
        blocks = [(i * 20, 20) for i in range(23)]
        expected = []
        for epoch in range(3):
            random = np.random.default_rng(42 + epoch)
            selected = [start + int(random.integers(length)) for start, length in blocks]
            expected.extend(selected[int(i)] for i in random.permutation(len(selected)))
        self.assertEqual(expected, list(itertools.islice(balanced_indices(blocks), len(expected))))
        validation = list(itertools.islice(balanced_indices(blocks, split="validation"), 32))
        self.assertEqual(validation[:16], validation[16:])

    def fixture(self, failing=False):
        dataset = object.__new__(AxolDataset)
        dataset.windows = [(0, 0)]
        dataset.episodes = {0: {"tasks": ["test"]}}
        dataset.manifest = {"camera_keys": [0, 1, 2, 3]}
        dataset.representation = "joint"
        dataset.numeric = lambda _: {"timestamp": np.arange(132) / 60}
        dataset.action_rows = lambda *_: np.zeros((33, 16), np.float32)
        alive, closed = [], []
        peak = [0]

        def frames(metadata, key, timestamps):
            try:
                for index in range(33):
                    if failing and key == 2 and index == 3:
                        raise ValueError("Camera timestamp mismatch")
                    pixels = np.full((600, 960, 3), key * 40 + index, np.uint8)
                    alive.append(weakref.ref(pixels))
                    peak[0] = max(peak[0], sum(ref() is not None for ref in alive))
                    yield pixels
            finally:
                closed.append(key)

        dataset._video = frames
        return dataset, closed, peak

    def test_frames_are_bounded_and_decoders_close(self):
        dataset, closed, peak = self.fixture()
        result = dataset[0]
        self.assertEqual(tuple(result["video"].shape), (3, 33, 192, 307))
        self.assertEqual(result["video"].dtype, torch.uint8)
        # The iterators may retain the previous set during the next yield.
        self.assertLessEqual(peak[0], 9)
        self.assertEqual(sorted(closed), [0, 1, 2, 3])
        self.assertEqual(int(result["video"][0, 32, 10, 10]), 32)
        self.assertEqual(int(result["video"][0, 32, 180, 290]), 152)

    def test_failed_camera_closes_other_decoders_without_silent_skip(self):
        dataset, closed, _ = self.fixture(failing=True)
        with self.assertRaisesRegex(ValueError, "timestamp"):
            dataset[0]
        self.assertEqual(sorted(closed), [0, 1, 2, 3])


if __name__ == "__main__":
    torch.set_num_threads(2)
    unittest.main()
