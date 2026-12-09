# 餐厅清洁机器人：仿真闭环与真实相机验证

本项目采用“仿真优先、相机验证、硬件接口预留”的路线。开发、编译、模型训练和仿真统一在 WSL Ubuntu 24.04 中进行。源码保留在共享目录，ROS 2 构建产物放在 WSL 原生 Linux 文件系统中。

## 当前已实现

- 相机内参数据结构与参数校验。
- 深度像素反投影到光学相机三维坐标系。
- 从实例分割掩膜中使用中位数深度估计目标三维中心。
- 单张图片的 Ultralytics YOLO/YOLO-Seg 验证入口。
- 可选的对齐深度图三维定位。
- 已在 ROS 2 Jazzy 中成功构建的 `CleaningTarget` 自定义消息包。
- 几何算法单元测试。
- ROS 2 Cyclone DDS 跨进程通信验证。
- Gazebo Harmonic 8.16 餐厅世界、RGB-D 相机、激光雷达、里程计和底盘速度控制。
- SLAM Toolbox 在线建图，以及 Nav2 `NavigateToPose` 实际导航目标验证。
- ROS 2 RGB-D 感知节点，可在确定性颜色分割和 YOLO-Seg 两种后端之间切换。
- Gazebo 目标位姿随机化、YOLO-Seg 合成数据生成和 CUDA 训练入口。
- 颜色后端与训练后 YOLO 后端均完成“图像分割 + 深度反投影 + `CleaningTarget` 发布”验证。
- 三维目标从 `camera_optical_frame` 转换到 `map`，自动生成带 0.65 m 安全距离的 Nav2 接近目标。

当前没有机械臂模型、MoveIt2、抓取/投放、擦拭轨迹、力控或真实相机验证，因此不能声称已经完成真实清洁任务。

## WSL 开发环境

已验证环境：

- WSL2 Ubuntu 24.04。
- ROS 2 Jazzy Desktop。
- Gazebo Harmonic 8.16。
- `ros_gz`、Nav2、SLAM Toolbox。
- Cyclone DDS，项目固定使用 `rmw_cyclonedds_cpp`。
- WSL 原生虚拟环境 `~/.venvs/clean_robot`。
- PyTorch 2.15.0 + CUDA 13.2、Ultralytics 8.4.230。
- NVIDIA GeForce RTX 5060 Laptop GPU 已完成 CUDA 张量运算验证。

进入 WSL 后加载项目环境：

~~~bash
cd /mnt/e/Users/shenwenjun/Documents/ChatGPT/clean_robot
source scripts/wsl_env.sh
~~~

如需重新创建模型训练环境：

~~~bash
bash scripts/wsl_setup_python.sh
source scripts/wsl_env.sh
~~~

构建 ROS 2 接口包：

~~~bash
bash scripts/wsl_build.sh
~~~

构建目录位于 `~/clean_robot_build`，不会在 Windows 挂载目录中生成 ROS 2 的 `build/install/log`。

执行 ROS 2 和 Gazebo 冒烟测试：

~~~bash
bash scripts/wsl_smoke_test.sh
~~~

分别验证餐厅仿真、Nav2 和 RGB-D 感知：

~~~bash
bash scripts/wsl_sim_smoke_test.sh
bash scripts/wsl_nav_smoke_test.sh
bash scripts/wsl_perception_smoke_test.sh
bash scripts/wsl_task_smoke_test.sh
~~~

执行 Python 几何测试：

~~~bash
python3 -m pytest -q
python3 -m clean_robot.validate_image --help
~~~

使用通用 COCO 模型验证纸杯等已知类别：

~~~bash
python3 -m clean_robot.validate_image \
  --image /path/to/table.jpg \
  --model yolo11n-seg.pt \
  --class-name cup
~~~

通用 COCO 模型没有完整的“污渍、残渣、垃圾”类别。正式项目需要使用自建数据集训练的权重。

如果已经有与 RGB 对齐的 uint16 深度图：

~~~bash
python3 -m clean_robot.validate_image \
  --image /path/to/rgb.png \
  --depth /path/to/depth.png \
  --camera-config configs/camera.example.yaml \
  --model /path/to/trash-seg.pt
~~~

`configs/camera.example.yaml` 中是占位内参，不能当作真实相机标定结果。

## ROS 2 接口

消息定义位于：

~~~text
ros2_ws/src/cleaning_interfaces/msg/CleaningTarget.msg
~~~

它区分 `pick`、`vacuum` 和 `wipe` 三类任务，并携带类别、置信度、三维位姿、区域轮廓与二维 ROI。

已在 Ubuntu 24.04 + ROS 2 Jazzy 环境中成功执行：

~~~bash
bash scripts/wsl_build.sh
~~~

构建后可执行 `ros2 interface show cleaning_interfaces/msg/CleaningTarget` 检查生成的接口。

## 餐厅仿真

第一版 Gazebo 世界已经包含：

- 封闭餐厅地面和墙体。
- 一张餐桌、纸杯、桌面污渍和垃圾桶。
- 简化的全向移动底盘。
- RGB-D 相机、三维点云和二维激光雷达。
- ROS 2 `/cmd_vel`、`/odom`、`/scan`、`/camera/image`、`/camera/depth_image` 等桥接主题。

启动无界面仿真：

~~~bash
source scripts/wsl_env.sh
ros2 launch cleaning_simulation restaurant.launch.py
~~~

执行完整冒烟测试：

~~~bash
bash scripts/wsl_sim_smoke_test.sh
~~~

该测试会检查 SDF、启动餐厅世界、接收激光/相机/里程计消息，持续发送底盘速度命令，并确认机器人里程计位置发生变化。

当前机器人只是用于导航和感知联调的简化全向底盘，还没有机械臂模型、MoveIt2 配置或抓取能力。

## SLAM 与 Nav2

启动在线建图：

~~~bash
source scripts/wsl_env.sh
ros2 launch cleaning_simulation mapping.launch.py
~~~

启动建图和 Nav2：

~~~bash
ros2 launch cleaning_simulation navigation.launch.py
~~~

自动验收会等待 SLAM 地图和 Nav2 生命周期节点进入 active 状态，再发送 `(1.0, 0.0)` 的 `NavigateToPose` 目标，并同时检查里程计实际位移：

~~~bash
bash scripts/wsl_nav_smoke_test.sh
~~~

已验证结果为导航动作成功，机器人 x 方向实际移动约 0.9 m。当前 Nav2 仍使用接近官方默认的控制参数和 `DiffDrive` 运动模型；底盘虽然能接收横向速度，但尚未进行全向运动模型调参。

感知到导航的自动闭环：

~~~bash
bash scripts/wsl_task_smoke_test.sh
~~~

该测试启动 Gazebo、SLAM、Nav2、RGB-D 感知和任务协调器。协调器把相机坐标中的三维垃圾点变换到地图坐标，保留 0.65 m 接近距离并发送 Nav2 目标。已验证 Nav2 返回成功，单次验收里程计移动约 0.57 m。这里的“完成”只表示到达可操作位置，不包含机械臂抓取。

## RGB-D 感知与模型训练

默认颜色分割后端用于稳定验证 ROS 2、RGB-D 同步和三维反投影，不代表真实脏污识别算法：

~~~bash
bash scripts/wsl_perception_smoke_test.sh
~~~

在 WSL 原生文件系统生成 12 张小型合成数据集：

~~~bash
bash scripts/wsl_dataset_smoke_test.sh \
  ~/clean_robot_artifacts/sim_dataset_smoke
~~~

执行 1 个 epoch 的 CUDA 训练冒烟测试：

~~~bash
bash scripts/wsl_training_smoke_test.sh \
  ~/clean_robot_artifacts/sim_dataset_smoke/data.yaml \
  ~/clean_robot_artifacts/train_smoke
~~~

训练权重位于：

~~~text
~/clean_robot_artifacts/train_smoke/smoke/weights/best.pt
~~~

用训练后的 YOLO-Seg 权重运行完整 RGB-D 感知测试：

~~~bash
PERCEPTION_BACKEND=yolo \
MODEL_PATH=~/clean_robot_artifacts/train_smoke/smoke/weights/best.pt \
MODEL_CONFIDENCE=0.05 \
MODEL_DEVICE=0 \
bash scripts/wsl_perception_smoke_test.sh
~~~

这组 12 张图、9 张训练/3 张验证、1 个 epoch 的实验只验证了“合成数据生成 → GPU 训练 → 权重加载 → ROS 2 在线推理 → 深度定位”链路。验证集 Mask mAP50 为 0.28，样本太少且阈值降到了 0.05，不能作为模型精度或泛化能力证据。正式训练应增加不同垃圾、材质、背景、光照、遮挡和无目标负样本，并独立保留真实相机测试集。

## 分阶段路线

1. 已完成：RGB-D 几何核心、ROS 2 消息、Gazebo 餐厅、SLAM/Nav2、目标自动接近、合成数据和 YOLO-Seg 训练/在线推理冒烟链路。
2. 下一阶段：扩充仿真资产和数据，建立独立验证集，训练达到可接受精度的垃圾/污渍/餐具分割模型。
3. 相机阶段：真实 RGB/RGB-D 标定、rosbag 录制回放、仿真到真实的精度评估。
4. 操作阶段：增加机械臂与末端执行器、MoveIt2、垃圾抓取/投放、污渍擦拭轨迹和行为树。
5. 策略阶段：在稳定的传统规划基线上评估 TidyBot++ 风格示教和 Diffusion Policy。
6. 可选硬件阶段：实现 TidyBot++ 或其他底盘/机械臂执行桥接层。

## 参考项目边界

- SmartVacuum 用于参考 ROS 2、SLAM、YOLO 和覆盖清扫结构，但其 `/dirt_target` 不是三维目标。
- TidyBot++ 用于参考移动机械臂、RPC 控制、MuJoCo 和策略训练，但不是 ROS 2 原生系统。
- 本项目不会直接拼接两个仓库，而是用明确的 ROS 2 消息和后端适配层连接感知、导航与执行。
