# Astra Pro RGB-D SLAM 实验

目标是拿着 Astra 在一小片室内场景中移动，连续估计相机的位置和朝向，并把不同视角的彩色点云拼到同一张图里。代码在 Ubuntu 24.04 / WSL2 运行，只用 CPU。C++ 负责真实相机采集，Python、OpenCV 和 SciPy 负责定位与建图。这里使用本项目的轻量关键帧位姿图实现。

## 在 VS Code 持续采集

连接相机后，按 `Ctrl+Shift+P`，选择「任务：运行任务」→「Astra：启动在线 SLAM」。预览窗口打开后持续采集。按 `Q`、`Esc` 或关闭窗口，程序会停止采集并保存轨迹和点云。输出路径显示在终端的 `SLAM output` 一行，原始彩色和深度帧保存在同一运行目录的 `sequence/`，采集时间越长，占用的磁盘空间越多。

## 先回放已经录好的 Astra 数据

以下命令在 **Ubuntu 终端**运行。回放可以反复调试同一批像素和时间戳。

```bash
cd ~/Cppdemo/Astra_YOLO_6D
PY=~/miniconda3/envs/rknn25/bin/python
BUILD=~/.cache/astra-yolo-6d-orbbec-build
RUN=$(mktemp -d output/slam_try_XXXXXX)
"$PY" scripts/rgbd_slam.py replay output/slam_hardware_seq "$RUN/replay"
cat "$RUN/replay/summary.json"
```

先看 `localized / frames`，再用 CloudCompare 打开结果目录里的 `map_m.ply`，单位为米。这个录制样本有 65 对图像，本机得到 64 个有效位姿。回放主要用来验证软件和观察现场数据质量。你还可以回放 `output/slam_astra_check` 作为失败案例，使用另一个新结果目录。

## 亲手做一次可量距离的实验

1. Windows PowerShell 执行 `usbipd list`。找到 `2bc5:0501` 彩色设备和 `2bc5:0403` 深度设备。若仍为之前的 `3-1` 和 `3-2`、状态为 Shared，执行下面两条。总线号如有变化，按当前显示的值替换。首次共享、设备权限和全新构建见 [README](README.md)。

   ```powershell
   usbipd attach --wsl --busid 3-1
   usbipd attach --wsl --busid 3-2
   ```

2. Ubuntu 里用 `lsusb` 确认两个 ID 都存在，关闭占用相机的预览窗口。给桌面放几本书、包装盒等有纹理的刚性物体，让不同深度的静止物体分布在画面各处。可从离相机约 0.8–2 m 开始。沿水平直线贴 A、B 两个标记，相距 0.30 m。在 A 点对准固定方向，留意镜头中心与标记的对应关系。
3. 在上节的同一个 Ubuntu 终端运行下列命令。启动预热期间保持静止。看到第一行 `INITIALIZED` 后，在 3–4 秒内缓慢从 A 移到 B，保持朝向，停约 1 秒，然后返回 A 并恢复起始朝向。300 是帧对数，实际可移动时间取决于采集速度。

   ```bash
   cmake --build "$BUILD" --target vision6d_slam_record -j2
   WALK=$(mktemp -d output/slam_walk_XXXXXX)
   "$PY" scripts/rgbd_slam.py live "$WALK/sequence" "$WALK/map" --frames 300
   cat "$WALK/map/summary.json"
   ```

4. `trajectory.tum` 每行依次为秒、x、y、z、qx、qy、qz、qw。下列命令算最远位移、最后一个有效位姿距起点的距离，并列出最后一帧的状态。先确认 B 处和结束时都跟踪成功；中途长时间丢失时，即使终点数值很小，也不足以评价整条轨迹。

   ```bash
   "$PY" - "$WALK/map" <<'PY'
   import json, sys
   from pathlib import Path
   import numpy as np
   result = Path(sys.argv[1])
   rows = [json.loads(line) for line in (result / "tracking.jsonl").read_text().splitlines()]
   if not any(row["T_world_camera"] is not None for row in rows):
       raise SystemExit("没有有效位姿，请检查光照、纹理和有效深度覆盖")
   poses = np.loadtxt(result / "trajectory.tum", ndmin=2)
   distances = np.linalg.norm(poses[:, 1:4] - poses[0, 1:4], axis=1)
   print("最远位移(m)", round(float(distances.max()), 3))
   print("最后有效位姿距起点(m)", round(float(distances[-1]), 3))
   print("最后一帧状态", rows[-1]["state"])
   PY
   ```

   初次练习可以把 **定位率 ≥90%、最远位移与 0.30 m 相差 ≤5 cm、返回残差 ≤5 cm** 当作自定的筛查标准。记录实际测量值并重复三次。手持复位误差、安装姿态、相机内参以及软件误差都会进入结果。要专门测试闭环，可加长路线、保留视野重叠，离开后从原方向重访起点，查看 `verified_loops` 和 `graph_updates`。短直线折返有可能只产生少量关键帧。

## 一帧数据如何变成地图

```mermaid
flowchart LR
  A[Astra UVC 彩色与 OpenNI2 深度] --> B[注册深度、主机时间戳、帧编号]
  B --> C[ORB 特征与带深度的参考点]
  C --> D[3D 到 2D 匹配、PnP RANSAC]
  D --> E{通过几何检查}
  E -->|通过| F[当前相机位姿]
  E -->|失败| G[搜索已有关键帧或报告 LOST]
  F --> H[选择关键帧与验证回环]
  H --> I[位姿图优化]
  I --> J[最终轨迹和彩色体素地图]
```

阅读代码时按以下顺序即可。

| 文件或函数 | 可以观察或调整的内容 |
|---|---|
| `apps/slam_record.cpp`、`config/astra.yaml` | 复用已有的 `AstraCamera`。当前为 640×480，配置频率 30 Hz，两路使用同样大小，启用深度到彩色注册。写入 RGB、16 位毫米深度和两路主机收帧时间 |
| `scripts/rgbd_slam.py` 的 `run`、`camera_model` | 在线与回放走同一个处理入口。默认 `--max-pair-ms 40`，超过主机收帧时间差就拒绝。当前实机 `camera_used.json` 记录 `openni_fov_approximation`。有同一分辨率、同一裁切的 RGB 实标定时，可传 `--rgb-calibration 标定.json` |
| `scripts/slam_core.py` 的 `features` | 全图最多取 1200 个 ORB 特征。有效深度特征少于 200 时在有测量的区域再提取最多 600 个，避免靠补造深度增加匹配。深度门限 0.35–5 m 是算法筛选范围，现场仍受 Astra 工作距离限制 |
| `match` | 描述子距离比 0.78，PnP 重投影门限 2.5 像素，同时检查可观测的当前深度、内点数及图像覆盖。先改善可见纹理与深度重叠，再用同一段录像比较门限 |
| `update`、`optimize` | 相对关键帧移动约 9 cm 或转过 10° 时可建关键帧。重访历史视角要通过时序间隔、离开后返回和几何一致性检查。优化固定第一关键帧、调整后续关键帧；小场景内搜索历史视图 |
| `scripts/rgbd_slam.py` 的 `write_map` | 按优化后的关键帧位姿拼点云，每 6 像素采样，体素边长 0.025 m。体素越小，细节和内存占用通常越多。地图分辨率与定位精度是两个指标 |

参考关键帧的一个三维点投影到当前图像时满足 `p_cur = R_cur_ref · p_ref + t_cur_ref`。OpenCV 的 PnP 给出参考到当前的变换，取逆以后才是当前相机在参考系里的位姿。世界坐标原点选第一帧成功定位的相机位置，初始光学坐标为 X 向右、Y 向下、Z 向前。

```text
T_world_camera = T_world_ref × inverse(T_current_ref)
p_world        = T_world_camera × p_camera
```

## 文件、状态与目标追踪的接口

- 录制目录的 `frames.jsonl` 保存帧号、彩色和深度的文件名、两路主机纳秒时间以及深度设备微秒时间。两路主机时间差只反映顺序读取的到达时差。RGB 曝光和深度曝光的物理时差还需运动实验测量。出现 `complete.json` 才表示录制完整。
- `tracking.jsonl` 每帧立即写入，适合后续目标处理按帧号与时间戳关联。`INITIALIZED` 建立原点，`TRACKED` 正常定位，`RELOCALIZED` 表示恢复了可用位姿。`UNINITIALIZED`、`LOST`、`PAIR_REJECTED` 的矩阵为空，应暂停更新该目标的地图坐标。
- `keypoints_with_depth` 是具有有效深度的特征数，`usable_depth_fraction` 是通过距离门限的像素比例。`inliers` 与 `rms_px` 用于检查匹配。`host_pose_age_ms` 在在线模式下表示从彩色主机读到帧，到算出本帧位姿的时间，包含落盘、等待和处理开销。
- `trajectory.tum` 保存最终优化后的有效位姿。`graph.json` 保留关键帧和相对约束，边的 i、j 索引对应关键帧数组。在线轨迹有 `revision`，闭环后早期位姿可能被修正。离线计算目标地图坐标时应使用同一帧时间戳的最终位姿。
- 接到已有 YOLO-Seg / ICP 时，先确认该帧确实有物体位姿，且两模块使用相同 RGB 光学坐标和内参。旧模块 `T_camera_object` 的平移单位为毫米，先把其最后一列的前三个数乘 0.001，再算 `T_world_object = T_world_camera × T_camera_object`。对没有固定模板的物体，可以先跟踪可靠的可见区域三维中心。跨帧物体 ID 关联、清扫或抓取决策、车体与机械臂标定及控制仍是下游工作。

## 软件与实机验收记录

```bash
"$PY" scripts/verify_slam.py
ctest --test-dir "$BUILD" --output-on-failure
```

第一条通过正常回放入口处理独立渲染的三维场景，与已知真值按时间戳直接对齐，检查空白帧、时间错配、重新定位、闭环和地图。希望保留自己这次的图像和报告时，可加 `--keep "$RUN/truth"`。第二条是已有 C++ 环境冒烟测试。

| 本机数据 | 结果 | 可以据此判断 |
|---|---|---|
| 真值折返，61 帧 | 59 帧有位姿；主动注入的 1 个空白帧和 1 个错时帧均被拒绝；同一次折返形成 5 条回环约束。平移 RMSE 3.22 mm、旋转 RMSE 0.089° | 能检查方向、尺度、失败处理及位姿图优化。数值针对该合成场景 |
| Astra 在线短测，65 帧 | 64 帧有位姿，丢失 1 帧后恢复。输入约 22 帧/秒，位姿延迟中位数约 34 ms，95 分位约 59 ms，0 条回环 | 当前机器能连续运行采集、定位、写轨迹与建图。该段没有外部运动真值 |
| 两段 Astra 录像回放 | 一段 50/50，另一段 9/36。后者可用深度像素占比的中位数约 11% | 仅画面清晰不足以保证定位。要检查带深度的特征是否覆盖画面，并检查注册轮廓及曝光模糊 |
| 《视觉 SLAM 十四讲》joinMap 的 5 张间隔较大的视图 | 只有起始图建立原点，其余 4 张丢失；源教材提供的位姿没有传给本项目估计器 | 当前跟踪依赖视图重叠，五张独立照片无法替代这套算法所需的连续视频 |

已有测量结果位于 `output/slam_truth_verified/verification.json`、`output/slam_hardware_result/summary.json`、`output/slam_astra_verified/summary.json`。当前生成的是局部三维点云地图。自动驾驶还需要底盘外参、可通行区域和避障规划；真实手持轨迹精度需要上面的物理实验或外部轨迹基准。
