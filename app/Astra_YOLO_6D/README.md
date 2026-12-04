# Astra Pro + YOLO-Seg 6D Vision

相机侧分割、点云、PCA/ICP、标定与无 CAD 双视角实验见 [相机实验 SOP](CAMERA_ONLY_SOP.md)。手持 Astra 做连续定位、回环、点云建图和录像回放见 [RGB-D SLAM 实验 SOP](SLAM_SOP.md)。下面保留采集层的构建和设备排查步骤。

采集层验证 Ubuntu 24.04 / WSL2 中的 Astra Pro RGB-D 取帧、注册状态和无损快照。实物对齐误差与绝对位姿精度需按 SOP 单独测量。

> 本目录是现有工程的仓库快照。从本仓库构建时，把下面命令里的 `-S ~/Cppdemo/Astra_YOLO_6D` 换成当前目录（例如 `<repo>/app/Astra_YOLO_6D`）。

## 构建

源码和构建目录均位于 WSL 原生文件系统中：

```bash
cmake \
  -S ~/Cppdemo/Astra_YOLO_6D \
  -B ~/.cache/astra-yolo-6d-orbbec-build \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON \
  -DOPENNI2_ROOT=$HOME/.local/opt/orbbec-openni

cmake --build ~/.cache/astra-yolo-6d-orbbec-build
ctest --test-dir ~/.cache/astra-yolo-6d-orbbec-build --output-on-failure
```

## Windows USB 透传

插入 Astra Pro 后，在管理员 PowerShell 中查看设备：

```powershell
usbipd list
```

分别记录 `Astra Pro HD Camera` 和 `ORBBEC Depth Sensor` 对应的 `BUSID`。不要选择电脑自带的 Chicony 摄像头。

首次共享：

```powershell
usbipd bind --busid <BUSID>
```

附加到 Ubuntu 24.04：

```powershell
usbipd attach --wsl Ubuntu-24.04 --busid <BUSID>
```

如果 RGB 和深度显示为不同 BUSID，需要分别执行。Audio 不是当前里程碑的必需设备。

## 运行设备探测

不要求相机存在，只检查程序和 OpenNI2 运行库：

```bash
~/.cache/astra-yolo-6d-orbbec-build/vision6d_camera_probe
```

插入并透传相机后的严格验收：

```bash
~/.cache/astra-yolo-6d-orbbec-build/vision6d_camera_probe --require-device
```

严格模式返回值：

- `0`：至少打开了一个 OpenNI2 设备，并打印了传感器模式。
- `2`：OpenNI2 初始化失败。
- `3`：OpenNI2 没有发现设备。
- `4`：发现设备但打开失败。
- `64`：命令行参数错误。

## 输出判断

Astra Pro 的 RGB 是独立 UVC 摄像头，深度主要通过 OpenNI2 获取。因此需要同时检查：

```text
v4l2_node_count > 0
openni.device_count > 0
sensor.depth=present
```

常见分支：

- 有 `/dev/video*`，但 `openni.device_count=0`：优先检查深度 USB 是否透传、USB 权限和 OpenNI2 厂商驱动。
- OpenNI2 能看到深度，但没有 Astra 对应 `/dev/video*`：优先检查 RGB USB 接口是否透传或是否被 Windows 程序占用。
- `registration.depth_to_color=unsupported`：不能直接用 RGB 掩码裁剪深度，后续需要 RGB/Depth 外参标定与软件配准。
- 程序只证明设备能力，不证明深度和彩色已经时间同步或像素对齐。

## 连续 RGB-D 采集基线

在项目根目录运行：

```bash
cd ~/Cppdemo/Astra_YOLO_6D
~/.cache/astra-yolo-6d-orbbec-build/vision6d_rgbd_capture \
  config/astra.yaml
```

当前配置使用 `/dev/video0` 的 `640x480 @ 30 FPS MJPG` 彩色流，以及
OpenNI2 的 `640x480 @ 30 FPS DEPTH_1_MM` 深度流。程序先预热 30 帧，再采集
300 帧，输出成功/失败帧数、有效深度比例、实际 FPS，以及顺序读取条件下的
RGB/Depth 主机时间差。这个时间差不是硬件同步误差，后续需要独立线程和时间戳
配对才能进一步优化。

## A4 对齐快照

把相机对准距离约 0.8--1.2 米的静止纸箱、书本或其他哑光物体，在项目根目录运行：

```bash
~/.cache/astra-yolo-6d-orbbec-build/vision6d_rgbd_snapshot \
  config/astra.yaml
```

输出目录为 `output/a4_snapshot/`：

- `color.png`：YOLO 后续使用的 8 位 BGR 彩色图。
- `depth_raw_mm.png`：16 位单通道毫米深度，0 表示无效深度。
- `depth_preview.png`：仅用于观察的伪彩色图，不能参与几何计算。
- `alignment_overlay.png`：彩色图与已注册深度的叠加图，用于人工检查轮廓。
- `metadata.yaml`：注册状态、内参、深度单位、有效比例和标定来源。

程序从 30 帧中选取有效深度比例最高的一帧，并重新读取保存的深度 PNG，验证其仍为 `CV_16UC1` 且每个像素与内存中的毫米值完全相同。

这台 Astra Pro 当前通过 `OBEXTENSION_ID_CAM_PARAMS` 返回的工厂内参和外参为 `NaN`。程序因此使用 OpenNI 水平/垂直视场角计算近似内参，并在元数据中明确记录：

```text
factory_parameters_valid: 0
intrinsics_source: openni_fov_approximation
color_to_depth_extrinsics_valid: 0
```

近似内参适合当前对齐学习和初步点云验证，但不能冒充精标结果。需要毫米级位姿精度时，应增加标定板实验并量化重投影误差。

不要复制 Ubuntu 26 的旧 `build/`、`CMakeCache.txt` 或系统动态库到 Ubuntu 24。旧项目只复用源码和算法结构，并在当前系统重新构建。
