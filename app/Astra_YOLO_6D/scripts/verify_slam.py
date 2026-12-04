"""Render an out-and-back RGB-D sequence; verify the normal replay executable against metric truth."""

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np
from rgbd_slam import write_json
from scipy.spatial.transform import Rotation


def render(path):
    path.mkdir()
    (path / "rgb").mkdir()
    (path / "depth").mkdir()
    w, h = 400, 300
    f = 355.0
    K = np.array([[f, 0, (w - 1) / 2], [0, f, (h - 1) / 2], [0, 0, 1]])
    info = {
        "resolution": [w, h],
        "K": K.tolist(),
        "distortion": [0] * 5,
        "depth_unit_m": 0.001,
        "registration_enabled": True,
        "intrinsics_source": "synthetic_known",
        "frame": "color_optical_frame",
    }
    write_json(path / "camera.json", info)
    rng = np.random.default_rng(405)
    yy, xx = np.indices((h, w))
    rays = np.stack(((xx - K[0, 2]) / f, (yy - K[1, 2]) / f, np.ones((h, w))), axis=-1)
    textures = []
    for _ in range(3):
        # Small unique patches survive subpixel viewpoint changes; no fiducials are passed to SLAM.
        texture = rng.integers(0, 256, (320, 480, 3), dtype=np.uint8)
        textures.append(cv2.resize(texture, (1440, 960), interpolation=cv2.INTER_CUBIC))
    truth = []
    direction = list(np.linspace(0, 1, 31)) + list(np.linspace(1, 0, 31)[1:])
    with (path / "frames.jsonl").open("w") as ff:
        for i, a in enumerate(direction):
            t = np.array([0.72 * a, 0.04 * np.sin(np.pi * a), 0.09 * a])
            rot = Rotation.from_euler(
                "yxz", [12 * a, -2 * a, 3 * np.sin(np.pi * a)], degrees=True
            )
            world_rays = rays @ rot.as_matrix().T
            image = np.zeros((h, w, 3), np.uint8)
            depth = np.zeros((h, w), np.uint16)
            # Intersect world-space textured planes from back to front (z-buffer).
            for level, (plane, left, right, top, bottom) in enumerate(
                (
                    (3.4, -20, 20, -20, 20),
                    (2.45, -0.85, 0.32, -0.76, 0.36),
                    (1.8, 0.32, 1.18, -0.12, 0.62),
                )
            ):
                z = (plane - t[2]) / world_rays[:, :, 2]
                x = t[0] + z * world_rays[:, :, 0]
                y = t[1] + z * world_rays[:, :, 1]
                mask = (x > left) & (x < right) & (y > top) & (y < bottom)
                color = cv2.remap(
                    textures[level],
                    (x * 270 + 600).astype("float32"),
                    (y * 270 + 400).astype("float32"),
                    cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_WRAP,
                )
                image[mask] = color[mask]
                depth[mask] = np.rint(1000 * z[mask]).astype(np.uint16)
            if i == 28:
                image.fill(0)
                depth.fill(0)
            name = f"{i:06}.png"
            assert cv2.imwrite(str(path / "rgb" / name), image)
            assert cv2.imwrite(str(path / "depth" / name), depth)
            ns = 1_000_000_000 + 50_000_000 * i
            row = {
                "id": i,
                "rgb": f"rgb/{name}",
                "depth": f"depth/{name}",
                "color_ns": ns,
                "depth_ns": ns + (60_000_000 if i == 32 else 1_000_000),
                "depth_device_us": 50_000 * i,
            }
            ff.write(json.dumps(row) + "\n")
            truth.append([ns * 1e-9, *t, *rot.as_quat()])
    write_json(path / "complete.json", {"frames": len(truth)})
    np.savetxt(path / "truth.tum", truth, fmt="%.9f")
    return np.array(truth)


def check(root):
    src, out = root / "sequence", root / "result"
    truth = render(src)
    subprocess.run(
        [sys.executable, Path(__file__).with_name("rgbd_slam.py"), "replay", src, out],
        check=True,
    )
    estimate = np.loadtxt(out / "trajectory.tum", ndmin=2)
    records = [json.loads(s) for s in (out / "tracking.jsonl").read_text().splitlines()]
    indices = [r["id"] for r in records if r["T_world_camera"] is not None]
    expected = truth[indices]
    np.testing.assert_allclose(estimate[:, 0], expected[:, 0], atol=1e-8, rtol=0)
    errors = np.linalg.norm(estimate[:, 1:4] - expected[:, 1:4], axis=1)
    angles = (
        Rotation.from_quat(estimate[:, 4:]).inv() * Rotation.from_quat(expected[:, 4:])
    ).magnitude()
    summary = json.loads((out / "summary.json").read_text())
    metrics = {
        "localized": len(indices),
        "frames": len(truth),
        "translation_rmse_m": float(np.mean(errors**2) ** 0.5),
        "rotation_rmse_deg": float(np.rad2deg(np.mean(angles**2) ** 0.5)),
        "endpoint_error_m": float(errors[-1]),
        "verified_loops": summary["verified_loops"],
    }
    write_json(root / "verification.json", metrics)
    print(json.dumps(metrics, indent=2))
    assert (
        indices[0] == 0
        and indices[-1] == len(truth) - 1
        and len(indices) >= 0.9 * len(truth)
    ), metrics
    assert records[28]["state"] == "LOST" and records[32]["state"] == "PAIR_REJECTED"
    assert all(records[i]["T_world_camera"] is None for i in (28, 32))
    assert (
        summary["states"].get("RELOCALIZED", 0) >= 1 and summary["graph_updates"] >= 1
    )
    assert summary["map_voxels"] > 500 and metrics["verified_loops"] >= 1
    assert (
        metrics["translation_rmse_m"] < 0.035 and metrics["rotation_rmse_deg"] < 1.5
    ), metrics
    assert metrics["endpoint_error_m"] < 0.04, metrics


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--keep",
        type=Path,
        help="new directory for sequence, trajectory, map and metrics",
    )
    a = p.parse_args()
    if a.keep:
        a.keep.mkdir(parents=True, exist_ok=False)
        check(a.keep)
    else:
        with tempfile.TemporaryDirectory() as work:
            check(Path(work))
