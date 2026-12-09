import numpy as np
import pytest

from clean_robot.camera_geometry import (
    CameraIntrinsics,
    GeometryError,
    deproject_pixel,
    estimate_target_from_mask,
)


def test_deproject_center_pixel() -> None:
    intrinsics = CameraIntrinsics(fx=500.0, fy=500.0, cx=320.0, cy=240.0)

    point = deproject_pixel(320.0, 240.0, 1.5, intrinsics)

    assert point == pytest.approx((0.0, 0.0, 1.5))


def test_deproject_offset_pixel() -> None:
    intrinsics = CameraIntrinsics(fx=500.0, fy=400.0, cx=320.0, cy=240.0)

    point = deproject_pixel(420.0, 200.0, 2.0, intrinsics)

    assert point == pytest.approx((0.4, -0.2, 2.0))


def test_estimate_uses_only_valid_mask_depth() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.5, cy=1.5)
    depth = np.zeros((4, 4), dtype=np.uint16)
    depth[1:3, 1:3] = np.array([[1000, 1100], [900, 1000]], dtype=np.uint16)
    mask = np.zeros((4, 4), dtype=bool)
    mask[1:3, 1:3] = True

    estimate = estimate_target_from_mask(depth, mask, intrinsics)

    assert estimate.pixel_u == pytest.approx(1.5)
    assert estimate.pixel_v == pytest.approx(1.5)
    assert estimate.depth_m == pytest.approx(1.0)
    assert estimate.position_x_m == pytest.approx(0.0)
    assert estimate.position_y_m == pytest.approx(0.0)
    assert estimate.valid_depth_pixels == 4


def test_estimate_rejects_mask_without_depth() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)
    depth = np.zeros((3, 3), dtype=np.uint16)
    mask = np.ones((3, 3), dtype=bool)

    with pytest.raises(GeometryError, match="no valid depth"):
        estimate_target_from_mask(depth, mask, intrinsics)


def test_estimate_rejects_shape_mismatch() -> None:
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.0, cy=1.0)

    with pytest.raises(GeometryError, match="same shape"):
        estimate_target_from_mask(
            np.ones((3, 3), dtype=np.uint16),
            np.ones((2, 2), dtype=bool),
            intrinsics,
        )
