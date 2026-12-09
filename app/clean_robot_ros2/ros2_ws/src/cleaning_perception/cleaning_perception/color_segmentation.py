"""Deterministic simulated-trash segmentation used as an integration baseline."""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class DetectedRegion:
    mask: np.ndarray
    x: int
    y: int
    width: int
    height: int
    confidence: float


def detect_red_region(
    image_bgr: np.ndarray,
    *,
    min_area_pixels: float = 50.0,
) -> DetectedRegion | None:
    """Return the largest saturated red region in a BGR image."""
    image = np.asarray(image_bgr)
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("image_bgr must have shape (height, width, 3)")

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    low_red = cv2.inRange(hsv, (0, 120, 70), (10, 255, 255))
    high_red = cv2.inRange(hsv, (170, 120, 70), (179, 255, 255))
    raw_mask = cv2.bitwise_or(low_red, high_red)

    kernel = np.ones((3, 3), dtype=np.uint8)
    raw_mask = cv2.morphologyEx(raw_mask, cv2.MORPH_OPEN, kernel)
    raw_mask = cv2.morphologyEx(raw_mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(
        raw_mask,
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )
    if not contours:
        return None

    contour = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(contour))
    if area < min_area_pixels:
        return None

    mask = np.zeros(raw_mask.shape, dtype=np.uint8)
    cv2.drawContours(mask, [contour], -1, 255, thickness=cv2.FILLED)
    x, y, width, height = cv2.boundingRect(contour)
    fill_ratio = area / float(max(1, width * height))
    return DetectedRegion(
        mask=mask.astype(bool),
        x=int(x),
        y=int(y),
        width=int(width),
        height=int(height),
        confidence=float(min(1.0, max(0.0, fill_ratio))),
    )
