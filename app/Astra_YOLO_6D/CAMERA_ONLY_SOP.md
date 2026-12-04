# Astra Pro 相机坐标系 6D 位姿实验

在 Ubuntu 24.04 的 WSL 终端运行下面的命令。当前模型是 COCO 80 类 YOLO11n-seg。上层用 Python 和 ONNX Runtime，下层用 C++17、OpenCV FLANN 和 Eigen。支持对单张已注册 RGB-D 快照里的多个实例分别估计。所有输出都是彩色相机光学坐标系（X 向右、Y 向下、Z 向前），长度单位 mm。

## 从已有样本跑起来

```bash
cd ~/Cppdemo/Astra_YOLO_6D
PY=~/miniconda3/envs/rknn25/bin/python
BUILD=~/.cache/astra-yolo-6d-orbbec-build
cmake --build "$BUILD" -j2
"$PY" scripts/run_scene.py output/a4_snapshot
"$PY" scripts/verify_geometry.py
```

第一条 Python 命令会打印新建的 `scene-...` 目录。打开其中的 `instances.png`，绿色轮廓及编号对应 `instance_编号/mask.png`。每个实例有一份 `result.json`。深度足够时还会输出 `cloud_mm.ply`，可在 CloudCompare 中打开。整个场景汇总在 `scene.json`。每次运行使用新的目录。

第二条命令从有真值的模型独立渲染深度，在临时目录里检查位姿的旋转方向、单位以及缺数据时的处理，并用多幅合成棋盘验证标定算法。真实目标的绝对精度要用实物测量。

没有实物时，可在已经生成的 `output/known_pose_demo` 反复调试 C++ 几何模块。将 `params.json` 中的 `voxel_mm` 从 2 改为 4（可以先复制一份配置到同一目录），把每次输出放在新目录。比较估计的最后一列与 `ground_truth.json` 的 (38, −20, 850) mm，并观察 `voxel_points`、`inlier_rmse_mm` 和运行时间。

```bash
DEMO=output/known_pose_demo
time "$BUILD/vision6d_geometry" "$DEMO" "$DEMO/mask.png" "$DEMO/params.json" part "$DEMO/my_trial01"
```

## 采自己的两张图，无需 CAD

1. 选一本硬封面的书或其他模型能识别的**刚性物体**。第一次实验只摆一件同类物品，让相机和物品静止，距离约 0.8–1.2 m，边缘与背景有明显深度差。
2. 拍第一帧，运行识别。打开 `instances.png`，找到对应物品的编号；再检查那一项的点云是否只包含该物品。下面的命令中 `scene-实际目录` 和 `instance_00` 需按你的实际输出替换。

```bash
"$PY" scripts/capture_checked.py output/view01
"$PY" scripts/run_scene.py output/view01
"$PY" scripts/make_reference.py output/poses/scene-实际目录/instance_00 output/book_reference
```

3. 固定相机，把同一物品小幅平移或旋转，保持第一视角的大部分表面可见。静止后采第二帧。

```bash
"$PY" scripts/capture_checked.py output/view02
"$PY" scripts/run_scene.py output/view02 --config output/book_reference/geometry.json
```

4. 查看第二次的 `result.json`。通过质量检查时，`T_camera_object` 的左上角 3×3 是 R，最后一列前三项是 t。它把模板坐标变到相机坐标，即 `p_camera = R * p_object + t`。这个实验的物体原点定义为第一帧可见点云的体素质心，参考方向定义为第一帧 PCA 主轴。首次定义保存在 `book_reference/reference_frame.json`。两次 t 之差是该参考原点在相机坐标中的位移。

书的矩形表面可能产生相差 180° 的等价解。用轮廓有缺口、几何不对称的刚体更容易验证方向；纯色贴纸只能改变彩色纹理，本实现的 ICP 使用几何点。参考模板按类别名选取，请确保两次都是同一个刚性物体，遮挡或翻到背面会降低匹配可靠性。以后有 CAD，可把同一物体的表面均匀采样为每行 `x y z` 的毫米 XYZ 文本，在配置的 `templates` 中将类别映射到文件路径（相对该配置）。导出时保留设计坐标原点和轴。

## 几何调试与参数

`scripts/run_scene.py: infer` 做等比缩放和补边，用类别内 NMS 筛实例，将实例的原型掩码去掉补边并还原到原始彩色像素网格。随后 `vision6d_geometry` 读取同一快照的掩码、16 位深度、标定元数据。先腐蚀边缘、按距离筛点，再保留掩码内四邻域深度连续的最大分量。相邻且同深度的桌面仍可能粘连，需要检查 PLY。这套基线适合轻度遮挡，不能自动分离所有接触物体。

对于校正后的相机射线 `(x_n,y_n,1)`，三维点为 `(x_n Z,y_n Z,Z)`。无畸变时 `x_n=(u-cx)/fx`、`y_n=(v-cy)/fy`。原始深度值 0 会被丢弃。模型有畸变参数时，通过 `undistortPoints` 得到归一化射线，掩码和深度图仍在原始像素网格上匹配。

| 参数 | 当前值 | 对结果的影响 |
|---|---:|---|
| `--conf`、`--iou` | 0.25、0.45 | 前者过滤低置信度实例，后者是同类别重叠框的 NMS 阈值 |
| `z_min_mm / z_max_mm` | 600 / 2000 | 抓取工作区的有效 Z 范围。用于几何计算，与快照伪彩色显示范围独立 |
| `mask_erode_px` | 1 | 腐蚀半径。可减少边缘背景点，太大会去掉细小零件 |
| `neighbor_jump_mm` | 25 | 相邻像素能归入同一表面的最大深度差。过小会分裂斜面，过大会连接前后景 |
| `min_points` | 80 | 最大连通分量在降采样前至少需要的像素数 |
| `voxel_mm` | 4 | 每个立方格保留一个平均点。越大点越少，速度提升，小特征也可能丢失 |
| `icp_gate_mm` | 15 | 建立 ICP 对应时允许的最大三维距离 |
| `min_observed_overlap` | 0.75 | 观测点中能在模板上找到有效对应的最低比例，取值 0–1 |
| `max_rmse_mm` | 5 | 接受候选解的最大内点均方根距离。这个残差衡量拟合程度，实际位姿误差需要真值 |

`apps/geometry.cpp` 负责像素反投影和点云提取。`src/pose/registration.cpp` 求协方差主轴，用 24 个右手坐标系的主轴排列和符号组合作为初值。点到点 ICP 将可见点匹配到模板，最终取逆输出模板到相机的变换。两个角度相差超过约 10° 且截断均方误差相差不超过 1 mm² 的合格解会触发歧义提示。此检查只能发现搜索到的多解。对于宽平面、严重遮挡或错误模板，低残差仍可能对应错误位姿。

| 状态 | 怎么处理 |
|---|---|
| `insufficient_depth / insufficient_geometry` | 检查目标掩码、距离和深度预览，再检查腐蚀半径和点数 |
| `visible_surface_only` | 可以查看可见质心和主轴；需要刚性参考模板才能匹配物体位姿 |
| `icp_rejected / degenerate_geometry` | 检查模型单位、对象是否相同、可见表面和初始角度 |
| `ambiguous_orientation` | 多个方向都能解释点云；换一个能看到不对称结构的视角 |
| `model_pose_candidate` | 有通过阈值的候选 4×4 矩阵，结合实物位移和旋转实验验收 |

## 对齐、尺寸和标定的实物 SOP

**对齐。** 在静止的硬物与远处背景之间选一条近似竖直的轮廓，在 `color.png` 中读取该边上、下端点的像素。下例四个数仅演示语法，换成实测像素。工具逐行比较彩色轮廓与非零深度台阶的水平偏移，同时报告可测行占比。若占比很低或边缘不在搜索范围，换一个清晰边缘重测，不用低覆盖率判合格。

```bash
"$PY" scripts/check_edge.py output/view01 --line 220 120 221 250
```

在图像左、中、右和两个距离重复，记录 `median_signed_dx_px`、`p95_abs_dx_px` 和 `coverage`。这是横向边缘误差，垂直错位还需要检查水平边。深度有效率反映覆盖率，无法验证对齐精度。

**尺寸。** 在同一个平面内标记两个点，用尺量出点间距，选取各自中心像素。示例用 100 mm，测试时替换为实测值。工具在各点周围 5×5 像素取有效深度中位数，混有明显前后景时会拒绝。记录中央和边缘处的尺寸误差。

```bash
"$PY" scripts/measure_span.py output/view01 --pixels 230 210 290 210 --known-mm 100
```

**RGB 标定。** 可用打印的黑白棋盘贴平，实测格边长。比如 10×7 个方格对应 9×6 个内角点。固定当前 UVC 的镜头设置、分辨率和裁切模式，收集约 16–25 个不同位置、距离和倾角的清晰视角，每次移动后再采图。沿用第一节的 PY，在每个视角运行采样命令并换一个目录名。

```bash
"$PY" scripts/capture_checked.py output/board/view01
# 其余视角分别保存为 view02、view03……
"$PY" scripts/calibrate_rgb.py output/board --cols 9 --rows 6 --square-mm 25 --out output/rgb_K.json
"$PY" scripts/run_scene.py output/view02 --rgb-calibration output/rgb_K.json
```

`--square-mm` 改为实测格长。标定工具记录成功和拒绝的照片、拟合 RMS 和每五张留出一张的像素 RMS。检查留出误差、视角覆盖和已知尺寸误差，再决定是否使用新 K。该 K 适用于同一原始 RGB 像素网格；先确认 D2C 与该网格一致。它不能单独求出 RGB–深度外参。用新的 K 比较两帧时，建议用同一标定重新生成参考点云。

**重复性与绝对误差。** 固定相机和模板，静止时独立采集 10 次，分别统计成功次数、t 的标准差、各 R 相对第一帧的夹角。再平移或旋转已知量，把观测差与实测值比较。分清可重复的偏差和随机抖动。缺少量具时先记录重复性，保留绝对误差一项待测。

## 运行记录与部署边界

本机已在 WSL 对既有 Astra 快照执行 YOLO11n-seg ONNX 推理，并与同权重的 PyTorch 在相同 640×640 补边设置下核对三张掩码。此样本上的三张掩码 IoU 四舍五入至三位小数均为 1.000。在 `output/poses/scene-zuddtmrb` 中，鼠标实例通过分割阈值，距离过滤后剩余 0 个像素，状态为 `insufficient_depth`。这次回放约 0.69 秒，含模型加载、文件 I/O 和每实例子进程，不能据此推算连续推理 FPS。

原始权重复用本机的 80 类 `yolo11n-seg.pt`，SHA256 为 `55ed65c56c91713d23e8402371c6c49a6fd84f257f7dce452e8d70e41dcbe152`。使用 Ultralytics 8.4.118 导出静态 ONNX，`opset=12, imgsz=640, dynamic=False, simplify=False`，无内嵌 NMS。复现时在能导出 Ultralytics 模型的环境运行 `yolo export model=models/yolo11n-seg.pt format=onnx imgsz=640 opset=12 dynamic=False simplify=False`。WSL 实测推理环境为 Python 3.10、ONNX Runtime 1.18、OpenCV-Python 4.11、NumPy 1.26；C++ OpenCV 为 4.6。模型类表可替换为同输出格式的自训练分割模型，换类后需重新测识别和点云。

现有镜头的内参来自 FOV 估算。不同次采集主机时间差无法证明曝光同步，尽量在静止时采样。`capture_checked.py` 对含已报告 JPEG 损坏警告的整批帧重新采集，最多三次，成功后保存日志。此筛查无法检测所有图像伪影。使用板端时可复用 ONNX、预处理/解码和毫米制点云接口；NPU 模型转换、量化后的掩码误差、板端内存/延时需要在具体硬件上测量。物理分拣另需机械臂、TCP 与相机到基座的标定。