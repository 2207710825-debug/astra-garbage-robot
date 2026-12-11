# 扫地机器人浏览器控制台

面向家庭用户的 Flask 浏览器界面，用于演示机器人状态、房间地图、工作模式和本地摄像头预览。

## 功能

- 地图与摄像头双视图。
- 建图/遥控、轻度垃圾清扫、区域清扫、收纳整理和宠物追踪五种工作模式。
- 不同工作模式对应不同视觉叠加效果。
- 浏览器摄像头权限申请、摄像头设备选择和关闭。
- 机器人状态、房间选择、清扫方式、吸力和演示任务控制。

> 当前检测框、宠物轨迹、覆盖率和抓取点是 UI 演示效果，不代表已接入真实视觉模型。

## WSL 运行

```bash
cd /home/shenwenjun/Cppdemo/astra-garbage-robot/app/robot_web_ui
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python web_backend.py
```

然后在 Windows Chrome 或 Edge 打开 <http://127.0.0.1:5000>。首次打开摄像头时需要允许浏览器访问本机摄像头。

## 最小验证

```bash
python -m py_compile web_backend.py
node --check static/js/app.js
```
