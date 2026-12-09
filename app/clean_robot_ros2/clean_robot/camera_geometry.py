"""Camera geometry that does not depend on ROS or a particular simulator."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Mapping

import numpy as np


class GeometryError(ValueError):
    """Raised when a target cannot be estimated from the supplied data."""


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    def __post_init__(self) -> None:
        if self.fx <= 0 or self.fy <= 0:
            raise GeometryError("fx and fy must be positive")

    @classmethod
    def from_mapping(cls, values: Mapping[str, object]) -> "CameraIntrinsics":
        try:
            return cls(
                fx=float(values["fx"]),
                fy=float(values["fy"]),
                cx=float(values["cx"]),
                cy=float(values["cy"]),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise GeometryError("camera config must contain numeric fx, fy, cx, cy") from exc


@dataclass(frozen=True)
class TargetEstimate:
    pixel_u: float
    pixel_v: float
    depth_m: float
    position_x_m: float
    position_y_m: float
    position_z_m: float
    valid_depth_pixels: int

    def to_dict(self) -> dict[str, float | int]:
        return asdict(self)


def deproject_pixel(
    pixel_u: float,
    pixel_v: float,
    depth_m: float,
    intrinsics: CameraIntrinsics,
) -> tuple[float, float, float]:
    """Convert one depth pixel into the optical camera coordinate frame."""
    if not np.isfinite(depth_m) or depth_m <= 0:
        raise GeometryError("depth_m must be finite and positive")

    x_m = (float(pixel_u) - intrinsics.cx) * depth_m / intrinsics.fx
    y_m = (float(pixel_v) - intrinsics.cy) * depth_m / intrinsics.fy
    return float(x_m), float(y_m), float(depth_m)


def estimate_target_from_mask(
    depth_image: np.ndarray,
    mask: np.ndarray,
    intrinsics: CameraIntrinsics,
    *,
    depth_scale: float = 0.001,
    min_depth_m: float = 0.1,
    max_depth_m: float = 5.0,
) -> TargetEstimate:
    """Estimate a robust 3D target center from a binary mask and depth image.

    The median depth suppresses isolated depth noise. The returned position uses
    the centroid of mask pixels that also contain a valid depth measurement.
    """
    depth = np.asarray(depth_image)
    target_mask = np.asarray(mask, dtype=bool)

    if depth.ndim != 2 or target_mask.ndim != 2:
        raise GeometryError("depth image and mask must both be two-dimensional")
    if depth.shape != target_mask.shape:
        raise GeometryError("depth image and mask must have the same shape")
    if depth_scale <= 0:
        raise GeometryError("depth_scale must be positive")
    if min_depth_m <= 0 or max_depth_m <= min_depth_m:
        raise GeometryError("depth limits are invalid")

    depth_m = depth.astype(np.float64, copy=False) * depth_scale
    valid_mask = (
        target_mask
        & np.isfinite(depth_m)
        & (depth_m >= min_depth_m)
        & (depth_m <= max_depth_m)
    )
    rows, cols = np.nonzero(valid_mask)
    if rows.size == 0:
        raise GeometryError("target mask contains no valid depth pixels")

    pixel_u = float(np.mean(cols))
    pixel_v = float(np.mean(rows))
    target_depth_m = float(np.median(depth_m[valid_mask]))
    position = deproject_pixel(pixel_u, pixel_v, target_depth_m, intrinsics)

    return TargetEstimate(
        pixel_u=pixel_u,
        pixel_v=pixel_v,
        depth_m=target_depth_m,
        position_x_m=position[0],
        position_y_m=position[1],
        position_z_m=position[2],
        valid_depth_pixels=int(rows.size),
    )
