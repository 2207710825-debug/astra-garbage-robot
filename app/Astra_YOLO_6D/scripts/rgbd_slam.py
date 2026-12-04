"""Record-and-track an Astra camera, or replay an indexed RGB-D sequence."""

import argparse
import json
import signal
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from slam_core import Tracker, inverse

ROOT = Path(__file__).resolve().parents[1]


def read_json(path):
    return json.loads(path.read_text())


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def camera_model(src, override):
    info = read_json(src / "camera.json")
    if (
        info["depth_unit_m"] != 0.001
        or not info["registration_enabled"]
        or info["frame"] != "color_optical_frame"
    ):
        raise ValueError(
            "Expected D2C-registered 16-bit millimetres on the RGB pixel grid"
        )
    if override:
        model = read_json(override)
        if model["grid"] != "raw_rgb" or model["resolution"] != info["resolution"]:
            raise ValueError("Calibration resolution/grid mismatch")
        info.update(
            K=model["K"],
            distortion=model["distortion"],
            intrinsics_source="rgb_chessboard",
        )
    K = np.asarray(info["K"])
    D = np.asarray(info["distortion"])
    if (
        K.shape != (3, 3)
        or not np.isfinite(K).all()
        or min(K[0, 0], K[1, 1]) <= 0
        or abs(np.linalg.det(K)) < 1e-9
        or D.shape != (5,)
        or not np.isfinite(D).all()
    ):
        raise ValueError("Invalid K or distortion")
    return info


def read_pair(src, row, size):
    rgb = cv2.imread(str(src / row["rgb"]), cv2.IMREAD_COLOR)
    depth = cv2.imread(str(src / row["depth"]), cv2.IMREAD_UNCHANGED)
    if (
        rgb is None
        or depth is None
        or depth.dtype != np.uint16
        or depth.shape != tuple(size[::-1])
        or rgb.shape[:2] != depth.shape
    ):
        raise ValueError(f"Invalid RGB-D pair {row['id']}")
    return rgb, depth


@contextmanager
def frames(args):
    src = args.sequence
    if args.command == "replay":
        done = read_json(src / "complete.json")
        with (src / "frames.jsonl").open() as f:
            rows = [json.loads(s) for s in f if s.strip()]
        if len(rows) != done["frames"] or not rows:
            raise ValueError("Incomplete sequence")
        yield iter(rows), None
    else:
        cmd = [str(args.recorder), str(args.config), str(src), str(args.frames)]
        with subprocess.Popen(
            cmd, stdout=subprocess.PIPE, text=True, bufsize=1
        ) as proc:
            try:
                stream = (
                    json.loads(s[7:]) for s in proc.stdout if s.startswith("@frame ")
                )
                yield stream, lambda: proc.send_signal(signal.SIGINT)
                if proc.wait() != 0 or not (src / "complete.json").exists():
                    raise RuntimeError(
                        "Astra recording failed; inspect recorder output"
                    )
            finally:
                if proc.poll() is None:
                    proc.terminate()


@contextmanager
def preview(enabled):
    if not enabled:
        yield None
        return

    title = "Astra RGB-D SLAM"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    try:
        yield title
    finally:
        cv2.destroyAllWindows()


def preview_image(rgb, depth, rec):
    # The display range is in millimetres. Keep invalid depth pixels black.
    intensity = np.clip((depth.astype(np.float32) - 300) * (255 / 2700), 0, 255)
    depth_color = cv2.applyColorMap(intensity.astype(np.uint8), cv2.COLORMAP_TURBO)
    depth_color[depth == 0] = 0
    image = np.hstack((rgb, depth_color))
    status = (
        f"Frame {rec['id']} | {rec['state']} | "
        f"Inliers: {rec['inliers']} | RGB-D gap: {rec['host_delta_ms']:.1f} ms"
    )
    cv2.rectangle(image, (0, 0), (image.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(
        image,
        status,
        (10, 23),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return image


def show_preview(title, rgb, depth, rec):
    cv2.imshow(title, preview_image(rgb, depth, rec))
    key = cv2.waitKey(1) & 0xFF
    try:
        visible = cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE)
    except cv2.error as exc:
        # OpenCV's Qt backend releases the GUI receiver when its last window closes.
        if exc.code != -27:
            raise
        return False
    if visible < 1:
        return False
    if key in (27, ord("q"), ord("Q")):
        cv2.destroyWindow(title)
        return False
    return True


def write_map(out, src, tracker, rows, stride=6, voxel=0.025):
    # Accumulate sums per metric voxel, retaining only keyframes' contributions.
    cells = {}
    for key in tracker.keys:
        rgb, d = read_pair(src, rows[key.image_id], tracker.size)
        yy, xx = np.mgrid[0 : d.shape[0] : stride, 0 : d.shape[1] : stride]
        z = d[yy, xx].ravel() * 0.001
        keep = (z >= tracker.zrange[0]) & (z <= tracker.zrange[1])
        uv = np.column_stack((xx.ravel(), yy.ravel()))[keep].astype(np.float64)
        if not len(uv):
            continue
        z = z[keep]
        xy = cv2.undistortPoints(uv[:, None, :], tracker.K, tracker.D).reshape(-1, 2)
        points = (
            np.column_stack((xy * z[:, None], z)) @ key.pose[:3, :3].T + key.pose[:3, 3]
        )
        color = rgb[yy, xx, ::-1].reshape(-1, 3)[keep]
        keys, indices = np.unique(
            np.floor(points / voxel).astype(np.int32), axis=0, return_inverse=True
        )
        values = np.column_stack((points, color, np.ones(len(points))))
        totals = np.zeros((len(keys), 7))
        np.add.at(totals, indices, values)
        for pos, stats in zip(keys, totals):
            k = tuple(pos)
            if k in cells:
                cells[k] += stats
            else:
                cells[k] = stats
    with out.open("w") as f:
        f.write(
            "ply\nformat ascii 1.0\ncomment units metres, first localized camera optical frame\n"
        )
        f.write(
            f"element vertex {len(cells)}\nproperty float x\nproperty float y\nproperty float z\n"
        )
        f.write(
            "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
        )
        for stats in cells.values():
            x, y, z, r, g, b = stats[:6] / stats[6]
            f.write(f"{x:.5f} {y:.5f} {z:.5f} {r:.0f} {g:.0f} {b:.0f}\n")
    return len(cells)


def run(args):
    src, out = args.sequence, args.output
    continuous = args.command == "live" and args.frames == 0
    if continuous and not args.preview:
        raise ValueError("Continuous capture requires --preview to stop recording")
    if args.command == "live" and (src.exists() or (not continuous and args.frames < 2)):
        raise ValueError(
            "For live capture select a new sequence directory and 0 or at least two frames"
        )
    if src.resolve() == out.resolve() or (
        args.command == "live"
        and (
            src.resolve() in out.resolve().parents
            or out.resolve() in src.resolve().parents
        )
    ):
        raise ValueError("Use separate sequence and result directories")
    out.mkdir(parents=True, exist_ok=False)
    cv2.setNumThreads(2)
    cv2.setRNGSeed(42)
    tracker = None
    history = []
    rows = {}
    last_id = last_time = -1
    started = time.monotonic()
    with (
        preview(args.preview) as window,
        frames(args) as (stream, stop_recording),
        (out / "tracking.jsonl").open("w", buffering=1) as log,
    ):
        for row in stream:
            if tracker is None:
                info = camera_model(src, args.rgb_calibration)
                tracker = Tracker(info["K"], info["distortion"], info["resolution"])
                write_json(out / "camera_used.json", info)
            fid, ts = row["id"], row["color_ns"]
            if fid <= last_id or ts <= last_time:
                raise ValueError(
                    f"Nonmonotonic frame index or color timestamp at {fid}"
                )
            last_id, last_time = fid, ts
            rows[fid] = row
            rgb, depth = read_pair(src, row, tracker.size)
            skew = abs(ts - row["depth_ns"]) / 1e6
            if skew > args.max_pair_ms:
                state, anchor, delta, match = "PAIR_REJECTED", None, None, None
                tracker.lost = True
            else:
                state, anchor, delta, match = tracker.update(fid, rgb, depth)
            online = tracker.keys[anchor].pose @ delta if anchor is not None else None
            rec = {
                "id": fid,
                "timestamp_ns": ts,
                "state": state,
                "keyframe": anchor,
                "revision": tracker.revision,
                "host_delta_ms": skew,
                "inliers": match.inliers if match else 0,
                "rgb_keypoints": tracker.feature_count
                if state != "PAIR_REJECTED"
                else None,
                "keypoints_with_depth": tracker.measured_feature_count
                if state != "PAIR_REJECTED"
                else None,
                "usable_depth_fraction": float(
                    np.mean(
                        (depth >= 1000 * tracker.zrange[0])
                        & (depth <= 1000 * tracker.zrange[1])
                    )
                ),
                "rms_px": match.rms_px if match else None,
                "T_world_camera": online.tolist() if online is not None else None,
            }
            if args.command == "live":
                rec["host_pose_age_ms"] = (time.monotonic_ns() - ts) * 1e-6
            print(json.dumps(rec, allow_nan=False), file=log)
            if fid % 20 == 0 or state in {"INITIALIZED", "RELOCALIZED"}:
                print(
                    f"{fid}: {state} | keyframes={len(tracker.keys)} loops={tracker.loops}",
                    flush=True,
                )
            history.append((ts, state, anchor, delta))
            if window is not None and not show_preview(window, rgb, depth, rec):
                window = None
                if continuous:
                    print("Stopping capture and saving SLAM results...", flush=True)
                    stop_recording()
    if tracker is None:
        raise ValueError("Empty sequence")
    if len(history) != read_json(src / "complete.json")["frames"]:
        raise ValueError("Record count mismatch")
    valid = 0
    with (out / "trajectory.tum").open("w") as traj:
        for ts, state, anchor, delta in history:
            if anchor is None:
                continue
            pose = tracker.keys[anchor].pose @ delta
            quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
            traj.write(
                f"{ts * 1e-9:.9f} "
                + " ".join(f"{v:.9f}" for v in (*pose[:3, 3], *quat))
                + "\n"
            )
            valid += 1
    write_json(
        out / "graph.json",
        {
            "keyframes": [
                {"id": k.image_id, "T_world_camera": k.pose.tolist()}
                for k in tracker.keys
            ],
            "edges": [
                {"i": i, "j": j, "T_i_j": inverse(m).tolist()}
                for i, j, m in tracker.edges
            ],
        },
    )
    vertices = write_map(out / "map_m.ply", src, tracker, rows)
    counts = {
        state: sum(row[1] == state for row in history)
        for state in sorted({row[1] for row in history})
    }
    report = {
        "backend": "project_orb_rgbd_keyframe_graph",
        "frames": len(history),
        "localized": valid,
        "states": counts,
        "keyframes": len(tracker.keys),
        "verified_loops": tracker.loops,
        "graph_updates": tracker.revision,
        "map_voxels": vertices,
        "elapsed_s": time.monotonic() - started,
        "sequence": str(src.resolve()),
        "max_host_pair_ms": args.max_pair_ms,
    }
    write_json(out / "summary.json", report)
    print(json.dumps(report, indent=2))
    return 0 if valid >= 2 else 2


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)
    for action in ("replay", "live"):
        cmd = sub.add_parser(action)
        cmd.add_argument("sequence", type=Path)
        cmd.add_argument("output", type=Path, help="new result directory")
        cmd.add_argument("--rgb-calibration", type=Path)
        cmd.add_argument("--max-pair-ms", type=float, default=40)
        cmd.add_argument(
            "--preview", action="store_true", help="show RGB, depth and tracking status"
        )
        if action == "live":
            cmd.add_argument(
                "--frames", type=int, default=200,
                help="number of frames, or 0 to capture until the preview closes",
            )
            cmd.add_argument("--config", type=Path, default=ROOT / "config/astra.yaml")
            cmd.add_argument(
                "--recorder",
                type=Path,
                default=Path.home()
                / ".cache/astra-yolo-6d-orbbec-build/vision6d_slam_record",
            )
    args = p.parse_args()
    if not np.isfinite(args.max_pair_ms) or args.max_pair_ms <= 0:
        p.error("max-pair-ms must be finite and positive")
    try:
        sys.exit(run(args))
    except (OSError, ValueError, RuntimeError, KeyError, cv2.error) as exc:
        sys.exit(f"SLAM: {exc}")
