from types import SimpleNamespace

import numpy as np

from cleaning_perception.yolo_segmentation import detect_yolo_region


class FakeModel:
    def __init__(self, result):
        self.result = result
        self.predict_kwargs = None

    def predict(self, **kwargs):
        self.predict_kwargs = kwargs
        return [self.result]


def test_detect_yolo_region_selects_best_target_mask() -> None:
    masks = np.zeros((3, 20, 30), dtype=np.float32)
    masks[0, 1:5, 1:5] = 1.0
    masks[1, 4:12, 8:20] = 1.0
    masks[2, 2:18, 2:28] = 1.0
    result = SimpleNamespace(
        boxes=SimpleNamespace(
            conf=np.array([0.3, 0.9, 0.99]),
            cls=np.array([0, 0, 1]),
        ),
        masks=SimpleNamespace(data=masks),
        names={0: "floor_trash", 1: "cup"},
    )
    model = FakeModel(result)

    region = detect_yolo_region(
        model,
        np.zeros((40, 60, 3), dtype=np.uint8),
        target_class="floor_trash",
        confidence=0.2,
        imgsz=320,
        device="0",
        min_area_pixels=20,
    )

    assert region is not None
    assert region.confidence == 0.9
    assert region.x == 16
    assert region.y == 8
    assert region.width == 24
    assert region.height == 16
    assert model.predict_kwargs["device"] == "0"
    assert model.predict_kwargs["imgsz"] == 320


def test_detect_yolo_region_rejects_missing_target_class() -> None:
    result = SimpleNamespace(
        boxes=SimpleNamespace(
            conf=np.array([0.8]),
            cls=np.array([1]),
        ),
        masks=SimpleNamespace(data=np.ones((1, 10, 10), dtype=np.float32)),
        names={1: "cup"},
    )

    assert (
        detect_yolo_region(
            FakeModel(result),
            np.zeros((10, 10, 3), dtype=np.uint8),
            target_class="floor_trash",
        )
        is None
    )
