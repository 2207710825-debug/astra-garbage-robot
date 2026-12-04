"""YOLO11-seg (static ONNX, without embedded NMS) -> original-grid masks -> C++ geometry."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import time

import cv2
import numpy as np
import onnxruntime as ort


def load_model(model):
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 4
    return ort.InferenceSession(str(model), opts, providers=["CPUExecutionProvider"])


def infer(image, model, conf, iou):
    return infer_frame(image, load_model(model), conf, iou)


def infer_frame(image, session, conf, iou, *, allowed_labels=None):
    inp = session.get_inputs()[0]
    _, _, h, w = inp.shape
    names = ast.literal_eval(session.get_modelmeta().custom_metadata_map["names"])
    oh, ow = image.shape[:2]
    scale = min(w / ow, h / oh)
    nw, nh = round(ow * scale), round(oh * scale)
    x, y = (w - nw) // 2, (h - nh) // 2
    canvas = np.full((h, w, 3), 114, np.uint8)
    canvas[y:y+nh, x:x+nw] = cv2.resize(image, (nw, nh))
    blob = cv2.dnn.blobFromImage(canvas, 1 / 255.0, swapRB=True)
    det, proto = session.run(None, {inp.name: blob})
    p = proto[0]
    flat_prototypes = p.reshape(len(p), -1)
    rows = det[0].T
    n = len(names)
    if rows.shape[1] != 4 + n + len(p):
        raise ValueError("Expected YOLO11-seg box, class scores and mask coefficients")
    scores = rows[:, 4:4+n]
    labels = scores.argmax(1)
    confidence = scores.max(1)
    boxes = rows[:, :4].copy()
    boxes[:, :2] -= boxes[:, 2:] / 2  # xywh top left, in letterboxed pixels
    instances = []
    for cls in np.unique(labels[confidence >= conf]):
        name = str(names[int(cls)])
        if allowed_labels is not None and name not in allowed_labels:
            continue
        candidates = np.flatnonzero((labels == cls) & (confidence >= conf))
        kept = cv2.dnn.NMSBoxes(boxes[candidates].tolist(), confidence[candidates].tolist(), conf, iou)
        for idx in candidates[np.asarray(kept, dtype=int).reshape(-1)]:
            logits = (rows[idx, 4+n:] @ flat_prototypes).reshape(p.shape[1:])
            logits = cv2.resize(logits, (w, h))[y:y+nh, x:x+nw]
            mask = cv2.resize(logits, (ow, oh)) > 0
            bx, by, bw, bh = boxes[idx]
            x0, x1 = np.clip(np.ceil((np.array([bx, bx+bw])-x)*ow/nw).astype(int), 0, ow)
            y0, y1 = np.clip(np.ceil((np.array([by, by+bh])-y)*oh/nh).astype(int), 0, oh)
            cropped = np.zeros_like(mask, dtype=np.uint8)
            cropped[y0:y1, x0:x1] = mask[y0:y1, x0:x1] * 255
            instances.append((int(cls), name, float(confidence[idx]), cropped))
    return sorted(instances, key=lambda item: -item[2])


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--model", type=Path, default=Path("models/yolo11n-seg.onnx"))
    parser.add_argument("--geometry", type=Path, default=Path.home()/".cache/astra-yolo-6d-orbbec-build/vision6d_geometry")
    parser.add_argument("--config", type=Path, default=Path("config/geometry.json"))
    parser.add_argument("--output", type=Path, default=Path("output/poses"))
    parser.add_argument("--conf", type=float, default=.25)
    parser.add_argument("--iou", type=float, default=.45)
    parser.add_argument("--rgb-calibration", type=Path, help="same raw UVC grid, output of calibrate_rgb.py")
    args = parser.parse_args()
    if not (0 < args.conf < 1 and 0 < args.iou < 1):
        parser.error("conf and iou must be between 0 and 1")
    src = args.snapshot.resolve()
    image = cv2.imread(str(src/"color.png"))
    if image is None:
        raise ValueError(f"Cannot read {src}/color.png")
    if not args.geometry.is_file():
        raise FileNotFoundError(args.geometry)
    start = time.perf_counter()
    instances = infer(image, args.model, args.conf, args.iou)
    inference_s = time.perf_counter()-start
    args.output.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="scene-", dir=args.output))
    report = {"snapshot": str(src), "model_sha256": hashlib.sha256(args.model.read_bytes()).hexdigest(),
              "inference_with_load_s": inference_s, "conf": args.conf, "iou": args.iou, "instances": []}
    preview = image.copy()
    for index, (cls, name, score, mask) in enumerate(instances):
        folder = out/f"instance_{index:02}"
        folder.mkdir()
        maskpath = folder/"mask.png"
        if not cv2.imwrite(str(maskpath), mask):
            raise IOError(maskpath)
        cmd = [args.geometry, src, maskpath, args.config.resolve(), name, folder]
        if args.rgb_calibration:
            cmd.append(args.rgb_calibration.resolve())
        subprocess.run(list(map(str, cmd)), check=True)
        result = json.loads((folder/"result.json").read_text())
        report["instances"].append({"class_id": cls, "label": name, "score": score,
                                    "directory": folder.name, "status": result["status"]})
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(preview, contours, -1, (30, 210, 60), 2)
        if contours:
            x, y, _, _ = cv2.boundingRect(max(contours, key=cv2.contourArea))
            cv2.putText(preview, f"{index} {name}", (x,max(18,y)), 0, .55, (30,210,60), 2)
    if not cv2.imwrite(str(out/"instances.png"), preview):
        raise IOError("Cannot write preview")
    report["elapsed_s"] = time.perf_counter()-start
    (out/"scene.json").write_text(json.dumps(report, indent=2))
    print(out.resolve())
    print(json.dumps(report["instances"], ensure_ascii=False))


if __name__ == "__main__":
    run()
