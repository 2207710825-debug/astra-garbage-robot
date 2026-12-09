import cv2
import numpy as np

from cleaning_perception.color_segmentation import detect_red_region


def test_detect_red_region_returns_largest_object() -> None:
    image = np.zeros((120, 160, 3), dtype=np.uint8)
    cv2.rectangle(image, (10, 10), (20, 20), (0, 0, 255), thickness=-1)
    cv2.rectangle(image, (70, 40), (120, 90), (0, 0, 255), thickness=-1)

    region = detect_red_region(image, min_area_pixels=20)

    assert region is not None
    assert region.x == 70
    assert region.y == 40
    assert region.width == 51
    assert region.height == 51
    assert region.mask[65, 95]


def test_detect_red_region_rejects_small_noise() -> None:
    image = np.zeros((60, 80, 3), dtype=np.uint8)
    image[10:12, 10:12] = (0, 0, 255)

    assert detect_red_region(image, min_area_pixels=20) is None
