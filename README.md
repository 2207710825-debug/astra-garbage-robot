# Astra 垃圾识别与清扫机器人

室内家用垃圾识别、建图、导航与模拟清扫的软件方案。

硬件基线：Orbbec Astra Pro RGB-D + 笔记本（Ubuntu 24.04 / WSL2）+ 差速底盘（STM32 + TB6612 + 500 线编码器）。当前阶段只做感知、模型、路径规划和小车运动；清扫/收纳用模拟接口，不装机械臂或清扫机构。

## 文档

- [完整方案](docs/PLAN.md)

## 代码

- [Astra Pro 真实相机与 RGB-D 实验](app/Astra_YOLO_6D/README.md)
- [ROS 2 餐厅清洁机器人仿真与训练](app/clean_robot_ros2/README.md)
- 模型权重和 `output/` 未上传；见 [模型说明](app/Astra_YOLO_6D/models/README.md)。

## 子项目分工

| 子项目 | 当前职责 |
|---|---|
| `app/Astra_YOLO_6D` | Astra Pro、OpenNI2、RGB-D 采集、标定、点云与相机侧 SLAM 实验 |
| `app/clean_robot_ros2` | ROS 2 Jazzy、Gazebo 餐厅仿真、SLAM Toolbox、Nav2、YOLO-Seg 训练与目标接近闭环 |

两者通过标准 RGB-D 主题衔接。后续真实相机接入时，由 Astra 工程提供彩色图、对齐深度图和相机内参，替换 ROS 2 仿真相机输入。

## 已确认的模式

| 模式 | 说明 |
|---|---|
| 建图/遥控 | 手动遥控走一圈，Astra RGB-D SLAM 建图；自动探索以后再加 |
| 轻度垃圾清扫 | 自己识别 8 类垃圾，自动选目标，导航到 0.6–1m，模拟清扫 |
| 区域清扫 | 手势指两个对角 + 张开手掌确认；UI 可编辑；弓字形遍历，模拟清扫 |
| 收纳整理 | 检测 `needs_review`，主人确认整理/垃圾/非垃圾；全图覆盖 + 顺路收纳停靠；模拟收纳 + 模拟清扫 |

`人跟随`、垃圾稳定 ID 注册表、自动探索列为后续/待确认。

## 当前状态

- 方案版本：v0.1
- 日期：2026-12-09
- 状态：Astra 相机实验和 ROS 2 仿真闭环已有独立实现；真实相机到 ROS 2、真实底盘联调待完成
- 训练模型：1 个（YOLO11s-seg，10 类基线）
- 额外预训练组件：MediaPipe Hands、可选 SAM/MobileSAM
- 机械臂/清扫机构/腕部相机：本阶段不做
