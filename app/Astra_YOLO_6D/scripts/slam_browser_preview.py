"""Display the latest SLAM frame in a browser on the same computer."""

import argparse
import json
import shutil
import subprocess
import time
from functools import lru_cache, partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
from urllib.parse import quote

import cv2
import numpy as np

from rgbd_slam import ROOT, preview_image


PAGE = """<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<title>Astra RGB-D SLAM</title>
<style>
body { margin: 2rem auto; padding: 0 1rem; max-width: 1280px; background: #16181c;
       color: #eee; font: 16px system-ui, sans-serif; }
img { width: 100%; }
section { margin: 1rem 0; padding: 1rem; border: 1px solid #555; }
li { margin: .5rem 0; }
button { margin-right: .75rem; padding: .35rem .6rem; }
</style>
<h1>Astra RGB-D SLAM</h1>
<p id="status" role="status">正在等待相机画面…</p>
<p id="decision" role="status" hidden></p>
<p id="latency" hidden></p>
<section id="acceptance" hidden>
  <h2>类别检测验收</h2>
  <p id="check-instructions"></p>
  <ul id="checks"></ul>
  <p id="check-summary" role="status"></p>
</section>
<img id="preview" alt="左侧为彩色画面，右侧为深度画面" hidden>
<script>
const image = document.querySelector('#preview');
const cameraStatus = document.querySelector('#status');
const decision = document.querySelector('#decision');
const latency = document.querySelector('#latency');
const acceptance = document.querySelector('#acceptance');
const litterMode = document.documentElement.dataset.mode === 'litter';
const cases = litterMode ? [
  ['只放纸屑', 8], ['只放纸团', 8], ['只放塑料瓶', 1], ['空场', 0],
] : [
  ['只放瓶子', 1], ['只放书', 2], ['只放勺子', 4],
  ['三件同时摆放', 7], ['空场', 0],
];
const checks = cases.map(([name, expected]) => ({name, expected}));
const materials = litterMode
  ? ['塑料', '金属', '玻璃', '纸类', '其它']
  : ['瓶子', '书', '勺子'];
document.querySelector('#check-instructions').textContent = litterMode
  ? '按按钮名称摆放物品后开始。纸屑和纸团均按纸类验收，每项采样 10 张实时画面，至少 8 张类别正确才通过。空场要求 10 张均未检出垃圾。'
  : '按按钮名称摆放物品后开始。每项采样 10 张实时画面，至少 8 张识别正确才通过。空场要求 10 张均未检出勺子、瓶子或书。';
const summary = document.querySelector('#check-summary');
let active, timer, frameId, live = false;
function updateChecks() {
  for (const check of checks) check.button.disabled = Boolean(active) || !live;
  const passed = checks.filter(check => check.passed).length;
  summary.textContent = passed === checks.length
    ? `类别检测验收通过 · ${passed}/${checks.length} 项`
    : `已通过 ${passed}/${checks.length} 项`;
}
function finishCheck(text, passed) {
  active.result.textContent = text;
  active.passed = passed;
  clearTimeout(timer);
  active = undefined;
  updateChecks();
}
for (const check of checks) {
  const row = document.createElement('li');
  check.button = document.createElement('button');
  check.button.textContent = check.name;
  check.result = document.createElement('span');
  check.result.textContent = '待验收';
  row.append(check.button, check.result);
  document.querySelector('#checks').append(row);
  check.button.onclick = () => {
    active = check;
    Object.assign(check, {
      lastFrame: frameId, samples: 0, matches: 0, passed: false,
      missed: 0, wrong: 0, extra: 0, unexpected: 0,
    });
    check.result.textContent = '采样中 0/10';
    timer = setTimeout(() => finishCheck('未完成 · 实时帧不足，重新测试', false), 12000);
    updateChecks();
  };
}
function recordFrame(id, detected) {
  if (!active || !live || !id || active.lastFrame === id) return;
  active.lastFrame = id;
  active.samples++;
  if (detected === active.expected) active.matches++;
  else if (!(detected & ~active.expected)) active.missed++;
  else {
    active.unexpected |= detected & ~active.expected;
    if (active.expected && !(detected & active.expected)) active.wrong++;
    else active.extra++;
  }
  active.result.textContent = `采样中 ${active.samples}/10`;
  if (active.samples === 10) {
    const passed = active.matches >= (active.expected === 0 ? 10 : 8);
    const unexpected = materials.filter((_, i) => active.unexpected & (1 << i));
    const details = [
      active.missed && `漏检 ${active.missed} 帧`,
      active.wrong && `认错类别 ${active.wrong} 帧`,
      active.extra && `有额外类别 ${active.extra} 帧`,
      unexpected.length && `误报类别：${unexpected.join('、')}`,
    ].filter(Boolean);
    finishCheck([
      `${passed ? '通过' : '未通过'} · 正确 ${active.matches}/10 帧`, ...details,
    ].join(' · '), passed);
  }
}
updateChecks();
let current;
async function refresh() {
  try {
    const response = await fetch('/frame.jpg', {cache: 'no-store'});
    if (!response.ok) throw new Error();
    const next = URL.createObjectURL(await response.blob());
    image.src = next;
    image.hidden = false;
    if (current) URL.revokeObjectURL(current);
    current = next;
    live = response.headers.get('X-SLAM-Live') === '1';
    cameraStatus.textContent = live
      ? '正在采集 · 左侧彩色，右侧深度' : '最后一帧 · 左侧彩色，右侧深度';
    const simulation = response.headers.get('X-Astra-Simulation');
    decision.hidden = !simulation;
    if (simulation) decision.textContent = decodeURIComponent(simulation);
    acceptance.hidden = !simulation;
    frameId = response.headers.get('X-Astra-Frame');
    const labels = response.headers.get('X-Astra-Labels');
    const age = response.headers.get('X-Astra-Frame-Age-Ms');
    latency.hidden = !live || age === null;
    if (!latency.hidden) latency.textContent = `采集取帧到预览响应约 ${age} 毫秒`;
    if (labels !== null) recordFrame(frameId, Number(labels));
  } catch {
    live = false;
    latency.hidden = true;
    cameraStatus.textContent = '正在等待相机画面…';
  } finally {
    updateChecks();
    setTimeout(refresh, live ? 40 : 250);
  }
}
refresh();
</script>
"""


def latest_frame(render, detect):
    source = "sequence/frames.jsonl" if detect else "map/tracking.jsonl"
    logs = (ROOT / "output").glob(f"slam_walk_*/{source}")
    for log in sorted(logs, key=lambda path: path.stat().st_mtime, reverse=True):
        with log.open("rb") as stream:
            end = stream.seek(0, 2)
            stream.seek(max(0, end - 8192))
            lines = stream.read(end - stream.tell()).split(b"\n")
        for line in reversed(lines[1:-1] if end > 8192 else lines[:-1]):
            record = json.loads(line)
            run = log.parent.parent
            name = f"{record['id']:06d}.png"
            sequence = run / "sequence"
            if detect:
                skew = abs(record["color_ns"] - record["depth_ns"]) / 1e6
                record = {
                    "id": record["id"], "timestamp_ns": record["color_ns"],
                    "state": "PAIR_REJECTED" if skew > 40 else "CAPTURE",
                    "inliers": 0, "host_delta_ms": skew,
                }
            frame, decision, detected = render(
                sequence / "rgb" / name, sequence / "depth" / name,
                json.dumps(record) if detect else line,
            )
            if frame:
                live = (
                    not (sequence / "complete.json").exists()
                    and time.time() - log.stat().st_mtime < 5
                )
                age = (time.monotonic_ns() - record["timestamp_ns"]) / 1e6
                return frame, live, decision, f"{run.name}-{record['id']}", detected, age
    return None, False, "", "", None, None


def simulated_detection(rgb, depth, session, paired, litter=False):
    from run_scene import infer_frame

    actions = {"spoon": "清扫", "bottle": "抓入垃圾盒", "book": "放入收纳盒"}
    label_bits = (
        {"plastic": 1, "metal": 2, "glass": 4, "paper": 8, "other": 16}
        if litter else {"bottle": 1, "book": 2, "spoon": 4}
    )
    detected = 0
    decisions = []
    instances = infer_frame(rgb, session, .30, .45, allowed_labels=None if litter else actions)
    for _, label, score, mask in instances:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        contour = max(contours, key=cv2.contourArea)
        region = np.zeros_like(mask)
        cv2.drawContours(region, [contour], -1, 255, cv2.FILLED)
        interior = cv2.erode(cv2.bitwise_and(region, mask), np.ones((3, 3), np.uint8))
        values = depth[(interior > 0) & (depth >= 600) & (depth <= 5000)]
        distance = float(np.median(values)) / 1000 if paired and values.size >= 12 else None
        detected |= label_bits.get(label.lower(), 0)
        depth_text = f"{distance:.2f} m" if distance is not None else "no depth"
        cv2.drawContours(rgb, [contour], -1, (40, 220, 90), 2)
        x, y, width, h = cv2.boundingRect(contour)
        if litter:
            center = (x + width / 2) / rgb.shape[1]
            direction = "左侧" if center < .4 else "右侧" if center > .6 else "居中"
            detail = f"{direction} · {depth_text}" if distance is not None else "深度无效，需重新定位"
            decisions.append(f"{label} {score:.0%} · {detail}")
        else:
            action = actions.get(label, "跳过")
            if action != "跳过" and distance is None:
                action = "停车，重新定位"
            decisions.append(f"{label} {score:.0%} · {depth_text} → {action}")
        baseline = min(rgb.shape[0] - 8, max(52, y + h))
        caption = f"{label} {score:.0%} | {depth_text}"
        cv2.putText(rgb, caption, (x, baseline), 0, .5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(rgb, caption, (x, baseline), 0, .5, (255, 255, 255), 1, cv2.LINE_AA)
    title = "垃圾候选" if litter else "模拟决策"
    return f"{title} · " + ("；".join(decisions) or "未检测到目标"), detected


def frame_renderer(session, model_name, litter=False):
    lock = Lock()

    @lru_cache(maxsize=1)
    def render(rgb_path, depth_path, line):
        rgb = cv2.imread(str(rgb_path))
        depth = cv2.imread(str(depth_path), cv2.IMREAD_UNCHANGED)
        if (rgb is None or depth is None or depth.dtype != np.uint16
                or rgb.shape[:2] != depth.shape):
            return None, "", None
        record = json.loads(line)
        decision = ""
        detected = None
        if session is not None:
            decision, detected = simulated_detection(
                rgb, depth, session, record["state"] != "PAIR_REJECTED", litter
            )
            decision = f"{model_name} · {decision}"
        ok, jpeg = cv2.imencode(".jpg", preview_image(rgb, depth, record))
        return (jpeg.tobytes(), decision, detected) if ok else (None, "", None)

    def locked_render(*args):
        with lock:
            return render(*args)

    return locked_render


class PreviewHandler(BaseHTTPRequestHandler):
    def __init__(self, *args, read_frame, page, **kwargs):
        self.read_frame = read_frame
        self.page = page
        super().__init__(*args, **kwargs)

    def do_GET(self):
        if self.path == "/":
            self.respond(200, "text/html; charset=utf-8", self.page)
        elif self.path == "/frame.jpg":
            try:
                frame, live, decision, frame_id, detected, age = self.read_frame()
            except (OSError, ValueError, cv2.error):
                frame, live, decision, frame_id, detected, age = None, False, "", "", None, None
            self.respond(
                200 if frame else 503, "image/jpeg", frame or b"",
                live, decision, frame_id, detected, age,
            )
        else:
            self.respond(404, "text/plain", b"Not found")

    def respond(self, status, content_type, data, live=False, decision="",
                frame_id="", detected=None, age=None):
        try:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-SLAM-Live", "1" if live else "0")
            if decision:
                self.send_header("X-Astra-Simulation", quote(decision[:800]))
            if detected is not None:
                self.send_header("X-Astra-Frame", frame_id)
                self.send_header("X-Astra-Labels", str(detected))
            if live and age is not None and age >= 0:
                self.send_header("X-Astra-Frame-Age-Ms", str(round(age)))
            self.end_headers()
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *_):
        pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--detect", action="store_true")
    parser.add_argument("--litter", action="store_true", help="use the TACO litter model")
    parser.add_argument("--model", type=Path, default=ROOT / "models/yolo11n-seg.onnx",
                        help="ONNX segmentation model for --detect")
    parser.add_argument("--no-open", action="store_true")
    args = parser.parse_args()
    if args.litter:
        args.detect = True
        args.model = ROOT / "models/yolo11s-taco-seg.onnx"
    session = None
    if args.detect:
        from run_scene import load_model

        session = load_model(args.model)
    render = frame_renderer(session, args.model.stem, args.litter)
    page = PAGE
    if args.litter:
        page = page.replace('<html lang="zh-CN">', '<html lang="zh-CN" data-mode="litter">')
        page = page.replace("Astra RGB-D SLAM", "Astra 垃圾识别")
    handler = partial(
        PreviewHandler, read_frame=partial(latest_frame, render, args.detect), page=page.encode()
    )
    with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
        url = f"http://localhost:{server.server_port}/"
        print(f"Astra browser preview: {url}", flush=True)
        if not args.no_open and shutil.which("explorer.exe"):
            subprocess.Popen(["explorer.exe", url])
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
