"""Estimate raw UVC RGB intrinsics using measured, planar chessboard views."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def calibrate(images, cols, rows, square):
    if min(cols, rows) < 3 or not np.isfinite(square) or square <= 0:
        raise ValueError("Use inner corner counts >=3 and measured positive square size in mm")
    pattern = (cols, rows)
    board = np.zeros((cols*rows, 3), np.float32)
    board[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2)*square
    points, files, rejected = [], [], []
    resolution = None
    for path in images:
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise ValueError(f"Unreadable: {path}")
        if resolution is None:
            resolution = img.shape[::-1]
        if img.shape[::-1] != resolution:
            raise ValueError(f"Resolution mismatch: {path}")
        found, corners = cv2.findChessboardCornersSB(img, pattern)
        if found:
            points.append(corners)
            files.append(str(path))
        else:
            rejected.append(str(path))
    if len(files) < 12:
        raise ValueError(f"Detected {len(files)} usable views; collect at least 12 distinct positions/tilts")
    train = [i for i in range(len(files)) if i % 5 != 0]
    rms, K, D, _, _ = cv2.calibrateCamera([board]*len(train), [points[i] for i in train],
                                           resolution, None, None)
    if not np.isfinite(K).all() or min(K[0,0], K[1,1]) <= 0 or not np.isfinite(D).all():
        raise ValueError("Invalid intrinsics. Check board dimensions and pose diversity")
    held = {}
    for i in range(0, len(files), 5):
        ok, r, t = cv2.solvePnP(board, points[i], K, D)
        if not ok:
            raise ValueError(f"Held-out PnP failed: {files[i]}")
        pred = cv2.projectPoints(board,r,t,K,D)[0]
        held[files[i]] = float(np.sqrt(np.mean(np.sum((pred-points[i])**2, axis=2))))
    return {"grid":"raw_rgb","resolution":resolution,"K":K.tolist(),"distortion":D.ravel().tolist(),
            "pattern_inner_corners":pattern, "square_mm":square, "train_rms_px":rms,
            "train_images":[files[i] for i in train],"held_out_rms_px":held,"rejected":rejected}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="per-view subdirectories with color.png")
    parser.add_argument("--cols", type=int, required=True)
    parser.add_argument("--rows", type=int, required=True)
    parser.add_argument("--square-mm", type=float, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = calibrate(sorted(args.folder.rglob("color.png")),args.cols,args.rows,args.square_mm)
    with args.out.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
    print("train RMS px:", result["train_rms_px"], "held-out RMS px:", result["held_out_rms_px"])
