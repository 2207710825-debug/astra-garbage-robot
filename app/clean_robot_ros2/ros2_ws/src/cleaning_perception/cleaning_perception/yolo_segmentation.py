"""Ultralytics YOLO-Seg adapter returning the project's common region type."""

from __future__ import annotations

from typing import Any

import cv2
import numpy as np

from .color_segmentation import DetectedRegion


def _as_numpy(value: Any) -> np.ndarray:
    """Convert NumPy arrays and torch-like tensors without importing torch."""
    if hasattr(value, "detach"):
        value = value.detach()
    if hasattr(value, "cpu"):
        value = value.cpu()
    if hasattr(value, "numpy"):
        value = value.numpy()
    return np.asarray(value)


def detect_yolo_region(
    model: Any,
    image_bgr: np.ndarray,
    *,
    target_class: str,
    confidence: float = 0.25,
    imgsz: int = 640,
    device: str | None = None,
    min_area_pixels: float = 50.0,
) -> DetectedRegion | None:
    """Return the highest-confidence segmentation mask for ``target_class``."""
    image = np.asarray(image_bgr)
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("image_bgr must have shape (height, width, 3)")

    predict_kwargs: dict[str, Any] = {
        "source": image,
        "conf": confidence,
        "imgsz": imgsz,
        "verbose": False,
    }
    if device:
        predict_kwargs["device"] = device

    results = model.predict(**predict_kwargs)
    if not results:
        return None

    result = results[0]
    boxes = getattr(result, "boxes", None)
    masks = getattr(result, "masks", None)
    if boxes is None or masks is None or getattr(masks, "data", None) is None:
        return None

    scores = _as_numpy(boxes.conf).reshape(-1)
    class_ids = _as_numpy(boxes.cls).astype(int).reshape(-1)
    mask_data = _as_numpy(masks.data)
    if not len(scores) or mask_data.ndim != 3:
        return None

    names = getattr(result, "names", {})
    candidates = [
        index
        for index, class_id in enumerate(class_ids)
        if str(names.get(int(class_id), class_id)) == target_class
        and index < mask_data.shape[0]
    ]
    if not candidates:
        return None

    selected = max(candidates, key=lambda index: float(scores[index]))
    mask_float = mask_data[selected].astype(np.float32)
    if mask_float.shape != image.shape[:2]:
        mask_float = cv2.resize(
            mask_float,
            (image.shape[1], image.shape[0]),
            interpolation=cv2.INTER_NEAREST,
        )
    mask = mask_float > 0.5
    area = int(np.count_nonzero(mask))
    if area < min_area_pixels:
        return None

    x, y, width, height = cv2.boundingRect(mask.astype(np.uint8))
    return DetectedRegion(
        mask=mask,
        x=int(x),
        y=int(y),
        width=int(width),
        height=int(height),
        confidence=float(scores[selected]),
    )
