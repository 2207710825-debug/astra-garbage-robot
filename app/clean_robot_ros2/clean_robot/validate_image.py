"""Run one YOLO detection on an image and optionally estimate its 3D center."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

from .camera_geometry import CameraIntrinsics, GeometryError, estimate_target_from_mask


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Validate garbage detection on one RGB image, with optional depth.",
    )
    parser.add_argument("--image", required=True, type=Path, help="RGB image path")
    parser.add_argument("--model", required=True, help="Ultralytics .pt model path or model name")
    parser.add_argument("--class-name", default=None, help="Only keep this model class")
    parser.add_argument("--conf", type=float, default=0.4, help="Minimum confidence")
    parser.add_argument("--depth", type=Path, help="Aligned depth PNG/TIFF or NumPy .npy file")
    parser.add_argument("--camera-config", type=Path, help="YAML intrinsics for the depth camera")
    parser.add_argument("--output-image", type=Path, help="Annotated output image")
    parser.add_argument("--output-json", type=Path, help="Detection result JSON")
    return parser


def _read_depth(path: Path) -> np.ndarray:
    if path.suffix.lower() == ".npy":
        depth = np.load(path)
    else:
        depth = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if depth is None:
        raise ValueError(f"could not read depth image: {path}")
    if depth.ndim != 2:
        raise ValueError("depth input must be a single-channel image")
    return depth


def _read_camera_config(path: Path) -> tuple[CameraIntrinsics, dict[str, float]]:
    with path.open("r", encoding="utf-8") as stream:
        raw = yaml.safe_load(stream) or {}
    camera = raw.get("camera", raw)
    intrinsics = CameraIntrinsics.from_mapping(camera)
    options = {
        "depth_scale": float(camera.get("depth_scale", 0.001)),
        "min_depth_m": float(camera.get("min_depth_m", 0.1)),
        "max_depth_m": float(camera.get("max_depth_m", 5.0)),
    }
    return intrinsics, options


def _select_detection(result: Any, class_name: str | None) -> int:
    if result.boxes is None or len(result.boxes) == 0:
        raise ValueError("model returned no detections")

    confidences = result.boxes.conf.detach().cpu().numpy()
    class_ids = result.boxes.cls.detach().cpu().numpy().astype(int)
    candidates = np.arange(len(confidences))
    if class_name is not None:
        candidates = np.array(
            [index for index, class_id in enumerate(class_ids) if result.names[class_id] == class_name],
            dtype=int,
        )
        if candidates.size == 0:
            raise ValueError(f"no detection matched class: {class_name}")
    return int(candidates[np.argmax(confidences[candidates])])


def _target_mask(result: Any, detection_index: int, image_shape: tuple[int, int]) -> np.ndarray:
    height, width = image_shape
    if result.masks is not None and detection_index < len(result.masks.data):
        mask = result.masks.data[detection_index].detach().cpu().numpy()
        return cv2.resize(mask, (width, height), interpolation=cv2.INTER_NEAREST) > 0.5

    x1, y1, x2, y2 = result.boxes.xyxy[detection_index].detach().cpu().numpy()
    x1 = max(0, min(width, int(np.floor(x1))))
    x2 = max(0, min(width, int(np.ceil(x2))))
    y1 = max(0, min(height, int(np.floor(y1))))
    y2 = max(0, min(height, int(np.ceil(y2))))
    mask = np.zeros((height, width), dtype=bool)
    mask[y1:y2, x1:x2] = True
    return mask


def _default_output_path(image_path: Path, marker: str, suffix: str) -> Path:
    return image_path.with_name(f"{image_path.stem}.{marker}{suffix}")


def run(args: argparse.Namespace) -> dict[str, object]:
    if (args.depth is None) != (args.camera_config is None):
        raise ValueError("--depth and --camera-config must be supplied together")

    image = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"could not read RGB image: {args.image}")

    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError("ultralytics is required; install the 'model' extra") from exc

    result = YOLO(args.model).predict(image, conf=args.conf, verbose=False)[0]
    detection_index = _select_detection(result, args.class_name)
    class_id = int(result.boxes.cls[detection_index].item())
    confidence = float(result.boxes.conf[detection_index].item())
    bbox = [float(value) for value in result.boxes.xyxy[detection_index].tolist()]
    mask = _target_mask(result, detection_index, image.shape[:2])

    payload: dict[str, object] = {
        "class_name": str(result.names[class_id]),
        "confidence": confidence,
        "bbox_xyxy": bbox,
        "has_3d_position": False,
    }

    if args.depth is not None:
        depth = _read_depth(args.depth)
        if depth.shape != image.shape[:2]:
            raise ValueError("RGB and aligned depth images must have the same resolution")
        intrinsics, depth_options = _read_camera_config(args.camera_config)
        estimate = estimate_target_from_mask(depth, mask, intrinsics, **depth_options)
        payload["has_3d_position"] = True
        payload["camera_frame_estimate"] = estimate.to_dict()

    overlay = image.copy()
    overlay[mask] = (0, 180, 0)
    annotated = cv2.addWeighted(image, 0.65, overlay, 0.35, 0.0)
    x1, y1, x2, y2 = [int(round(value)) for value in bbox]
    cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
    label = f"{payload['class_name']} {confidence:.2f}"
    cv2.putText(annotated, label, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    output_image = args.output_image or _default_output_path(args.image, "annotated", args.image.suffix)
    output_json = args.output_json or _default_output_path(args.image, "result", ".json")
    output_image.parent.mkdir(parents=True, exist_ok=True)
    output_json.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output_image), annotated):
        raise ValueError(f"could not write annotated image: {output_image}")
    output_json.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return payload


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        payload = run(args)
    except (GeometryError, RuntimeError, ValueError) as exc:
        parser.exit(2, f"error: {exc}\n")
    print(json.dumps(payload, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
