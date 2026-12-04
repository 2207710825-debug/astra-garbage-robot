# 模型文件

本仓库不包含 `.pt` / `.onnx` 权重，原因：

- 单个文件较大，仓库克隆会明显变慢；
- 第三方模型有各自的许可（Ultralytics 模型为 AGPL-3.0）；
- 现有 TACO 权重是自训练产物，体积约 40MB，不适合直接放进普通 Git 仓库。

## 程序期望的文件

| 文件 | 用途 |
|---|---|
| `yolo11n-seg.onnx` / `.pt` | `scripts/run_scene.py` 默认模型（COCO 80 类） |
| `yolo11s-seg.onnx` / `.pt` | 官方 YOLO11s 对照 |
| `yolo11s-taco-seg.onnx` / `.pt` | 垃圾/材质 5 类模型，`slam_browser_preview.py --litter` 使用 |

## 导出 COCO YOLO11-seg

```bash
yolo export model=yolo11n-seg.pt format=onnx imgsz=640 opset=12 dynamic=False simplify=False
yolo export model=yolo11s-seg.pt format=onnx imgsz=640 opset=12 dynamic=False simplify=False
```

## 自训练垃圾模型

方案 v0.1 的 10 类室内垃圾模型需要按 `docs/PLAN.md` 的类别表重新采集/标注/训练，再导出静态 ONNX。现有 `yolo11s-taco-seg` 是 TACO 5 类材质模型，不能直接满足新类别体系。

## 许可

- Ultralytics YOLO：AGPL-3.0；
- 其他依赖（OpenCV、Eigen、OpenNI2、yaml-cpp、spdlog、nlohmann/json）遵循各自许可。
