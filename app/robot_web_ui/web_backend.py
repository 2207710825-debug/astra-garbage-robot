# -*- coding: utf-8 -*-
"""Demo backend for the household cleaning-robot browser interface."""

from copy import deepcopy
from pathlib import Path
import threading
import time

from flask import Flask, jsonify, render_template, request


BASE_DIR = Path(__file__).resolve().parent

app = Flask(
    __name__,
    template_folder=str(BASE_DIR / "templates"),
    static_folder=str(BASE_DIR / "static"),
)

ROOMS = {
    "living_room": "客厅",
    "dining_room": "餐厅",
    "kitchen": "厨房",
    "bedroom": "卧室",
}
MODES = {
    "smart": "智能清扫",
    "vacuum": "仅吸尘",
    "edge": "沿边清扫",
    "spot": "重点清扫",
}
WORK_MODES = {
    "mapping": "建图 / 遥控",
    "light_garbage": "轻度垃圾清扫",
    "area_clean": "区域清扫",
    "tidy": "收纳整理",
    "pet_tracking": "宠物追踪",
}
SUCTION_LEVELS = {
    "quiet": "安静",
    "standard": "标准",
    "strong": "强力",
    "max": "超强",
}
STATUS_LABELS = {
    "idle": "待机",
    "cleaning": "正在清扫",
    "paused": "已暂停",
    "returning": "正在回充",
    "docked": "充电中",
}

_state_lock = threading.Lock()
_last_update = time.monotonic()
_return_started_at = None
_robot_state = {
    "demo": True,
    "online": True,
    "status": "docked",
    "battery": 86.0,
    "docked": True,
    "mode": "smart",
    "work_mode": "light_garbage",
    "suction": "standard",
    "selected_rooms": list(ROOMS),
    "today": {
        "area_m2": 36.8,
        "duration_seconds": 42 * 60,
        "waste_cleaned": 18,
    },
    "task": None,
    "consumables": {
        "dust_bin": 24,
        "filter_life": 78,
    },
    "pet_avoidance": True,
}


def _advance_demo_state():
    """Advance a small deterministic demo while a cleaning task is active."""
    global _last_update, _return_started_at

    now = time.monotonic()
    elapsed = min(now - _last_update, 5.0)
    _last_update = now

    if _robot_state["status"] == "returning":
        if _return_started_at and now - _return_started_at >= 6:
            _robot_state["status"] = "docked"
            _robot_state["docked"] = True
            _robot_state["task"] = None
            _return_started_at = None
        return

    if _robot_state["status"] != "cleaning":
        return

    _robot_state["battery"] = max(10.0, _robot_state["battery"] - elapsed / 180)
    _robot_state["today"]["area_m2"] += elapsed * 0.018
    _robot_state["today"]["duration_seconds"] += elapsed

    task = _robot_state["task"]
    if task:
        task["area_m2"] += elapsed * 0.018
        task["duration_seconds"] += elapsed
        task["progress"] = min(96, task["progress"] + elapsed * 0.08)


def _public_state():
    state = deepcopy(_robot_state)
    state["battery"] = round(state["battery"])
    state["status_label"] = STATUS_LABELS[state["status"]]
    state["mode_label"] = MODES[state["mode"]]
    state["work_mode_label"] = WORK_MODES[state["work_mode"]]
    state["suction_label"] = SUCTION_LEVELS[state["suction"]]
    state["selected_room_names"] = [ROOMS[room] for room in state["selected_rooms"]]
    state["today"]["area_m2"] = round(state["today"]["area_m2"], 1)
    state["today"]["duration_min"] = round(state["today"]["duration_seconds"] / 60)
    if state["task"]:
        state["task"]["area_m2"] = round(state["task"]["area_m2"], 1)
        state["task"]["duration_min"] = round(state["task"]["duration_seconds"] / 60)
        state["task"]["progress"] = round(state["task"]["progress"])
    return state


def _response(message=None):
    payload = {"ok": True, "robot": _public_state()}
    if message:
        payload["message"] = message
    return jsonify(payload)


def _error(message, status_code=400):
    return jsonify({"ok": False, "error": message}), status_code


@app.get("/")
def index():
    return render_template("index.html")


@app.get("/api/robot/status")
def robot_status():
    with _state_lock:
        _advance_demo_state()
        return _response()


@app.post("/api/robot/command")
def robot_command():
    global _return_started_at

    payload = request.get_json(silent=True) or {}
    action = payload.get("action")

    with _state_lock:
        _advance_demo_state()

        if action == "start":
            selected_rooms = payload.get("rooms") or list(ROOMS)
            invalid_rooms = [room for room in selected_rooms if room not in ROOMS]
            if invalid_rooms:
                return _error(f"未知房间：{', '.join(invalid_rooms)}")

            work_mode = payload.get("work_mode", _robot_state["work_mode"])
            if work_mode not in WORK_MODES:
                return _error("不支持的工作模式")

            _robot_state["work_mode"] = work_mode
            _robot_state["selected_rooms"] = list(dict.fromkeys(selected_rooms))
            _robot_state["status"] = "cleaning"
            _robot_state["docked"] = False
            _return_started_at = None
            _robot_state["task"] = {
                "rooms": _robot_state["selected_rooms"],
                "area_m2": 0.0,
                "duration_seconds": 0.0,
                "progress": 3.0,
            }
            return _response(f"{WORK_MODES[_robot_state['work_mode']]}任务已开始")

        if action == "pause":
            if _robot_state["status"] != "cleaning":
                return _error("机器人当前不在清扫中", 409)
            _robot_state["status"] = "paused"
            return _response("清扫已暂停")

        if action == "resume":
            if _robot_state["status"] != "paused":
                return _error("当前没有可继续的暂停任务", 409)
            _robot_state["status"] = "cleaning"
            return _response("继续清扫")

        if action == "dock":
            _robot_state["status"] = "returning"
            _robot_state["docked"] = False
            _return_started_at = time.monotonic()
            return _response("机器人正在返回充电座")

        if action == "locate":
            return _response("机器人已发出定位提示音")

        if action == "set_preferences":
            mode = payload.get("mode", _robot_state["mode"])
            suction = payload.get("suction", _robot_state["suction"])
            work_mode = payload.get("work_mode", _robot_state["work_mode"])
            if mode not in MODES:
                return _error("不支持的清扫方式")
            if suction not in SUCTION_LEVELS:
                return _error("不支持的吸力档位")
            if work_mode not in WORK_MODES:
                return _error("不支持的工作模式")
            _robot_state["mode"] = mode
            _robot_state["suction"] = suction
            _robot_state["work_mode"] = work_mode
            return _response("工作模式与清扫设置已更新")

        return _error("不支持的机器人指令")


if __name__ == "__main__":
    print("扫地机器人用户端运行中：http://127.0.0.1:5000")
    print("当前为演示模式，控制指令不会发送到真实机器人。")
    app.run(host="0.0.0.0", port=5000, debug=False, threaded=True)
