# Hawkins 长走廊 LIO

[Hawkins.yaml](../src/super_lio/config/Hawkins.yaml) 适用于 RC2 的 VLP-16 和 200 Hz Epson IMU。节点只消费雷达和 IMU。参考算法来自 `livo_kiss_btc` 的 `8488812` 版本，在 Super-LIO 的 ESKF、OctVoxMap 和 ROS 1 Noetic 接口上实现。相机、BTC 检索和回环后端不在这条处理链中。其他传感器配置默认关闭新增算法。

## 运行

先按[工作区说明](../README.md)安装依赖。在工作区根目录启动节点，Hawkins 默认关闭 RViz。用 `rviz:=true` 打开可视化，用 `params_file:=/absolute/path/to/config.yaml` 切换配置。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON
source devel/setup.bash
roslaunch super_lio Hawkins.launch
```

在另一个终端播放已解码的 ROS 1 数据包。请将示例路径替换为本地文件路径。原始 Velodyne packets 需先解码为包含逐点时间的点云。重新回放时请重启节点，避免把两次回放的时间和地图混在一起。

```bash
source /opt/ros/noetic/setup.bash
bag=/path/to/livo.bag
rosbag play "$bag" --topics /velodyne_points /imu/data
```

- `/velodyne_points` 为 `sensor_msgs/PointCloud2`，`header.stamp` 为扫描起点，`time` 为 float32 秒偏移。外参按 `p_I = R_IL p_L + t_IL` 变换，配置按平移和旋转矩阵的列序填写。
- `/imu/data` 为 `sensor_msgs/Imu`，加速度和角速度分别使用 m/s² 和 rad/s。启动时需要一段静止数据。
- `/lio/odom`、`world → imu` 的 TF、路径、世界系点云和 PCD 使用同一次输出位姿。高频 IMU 里程计使用最近一次的世界系变换。匹配用的局部地图和 ESKF 保持在局部坐标系，避免把同批 IMU 作为独立观测重复更新。

### 时间与滤波状态

启用末端插值时，位姿时间为扫描末端。关闭时，位姿和积分起点都采用最后一条已处理的真实 IMU 时间。每次激光校正后，高频预测器从该时刻重算已经收到的后续 IMU 样本，不重复发布历史消息。`/lio/robo/odom` 的速度包含 IMU 与机器人原点之间的杆臂效应，线速度和角速度均用子坐标系表示。

[ESKF](../src/super_lio/src/lio/ESKF.cpp) 利用激光仅直接观测位姿这一结构，用 6 维 Cholesky 分解求解，并通过互协方差更新 18 维状态。每帧仅在最后一次迭代计算完整后验协方差，并归一化旋转。若分解失败或更新出现非有限值，则恢复本帧 IMU 预测并跳过入图。

## 前端参数

以下参数位于 YAML 的 `lio → frontend` 下。节点启动后可用 `rosparam get /super_lio_node/lio/frontend` 查看。

| 参数 | Hawkins 设置 | 作用 |
| --- | --- | --- |
| `stationary_init` | true | 用滑动窗口估计陀螺偏置和重力方向。此模式只作用于建图初始化，固定地图重定位保留 NDT 和 ICP 初始化 |
| `stationary_duration`、`stationary_gyro_max`、`stationary_acc_std` | 1.0 s、0.05 rad/s、0.10 m/s² | 至少 30 条真实 IMU 样本，检查峰值角速率、加速度波动以及均值模长 |
| `interpolate_scan_end` | true | 插值到最后一个保留回波的时刻。保留右侧实测样本供下一帧使用，插值样本不参与静止判定和输出修正 |
| `pcl_aligned_closest` | true | 以原点为体素角点，保留最靠近中心的真实回波，稳定处理负坐标和等距点 |
| `adaptive_support`、`min_plane_spread_ratio` | true、0.05 | 在 OctVoxMap 中先用 3³ 子体素拟合 PCA 平面，约束不足时扩大至 5³，拒绝线状支持 |
| `selective_reassoc` | true | 第一次位姿修正后只重查跨格、残差超限或移动明显的失配点，之后复用平面并重算残差 |
| `grazing_noise_m` | 0 | 旧版额外的斜入射误差项。启用测距和光束角模型时默认关闭 |
| `range_std_m`、`beam_std_deg` | 0.02 m、0.05° | 雷达测距及光束方向的噪声参数。未指定时均为零 |
| `normal_weight` | 0.1 | 每个扫描平面的法向一致性权重。设为零或省略时跳过扫描法向提取和关联 |
| `normal_voxel_size_m` | 1.0 | 在去畸变后的 IMU 坐标系内提取法向的体素边长，单位 m，与地图分辨率独立 |
| `corridor_mode` | monitor | 按空间面块统计激光约束，消去旋转耦合并检测弱方向。每 100 帧打印谱和弱方向数量 |
| `corridor_tau_s` | 11.0 | 输出端的惯性修正时间常数。零关闭，正值要求建图、静止初始化、重力对齐和扫描末端插值 |

`corridor_mode` 与输出修正可分别开关。`"off"` 跳过几何分析，`monitor` 每帧只在最后一次线性化后诊断，`project` 每次迭代都对激光信息矩阵和右端向量做弱方向投影。恢复到充分约束需连续三帧确认。投影模式在独立面块不足或两组弱轴冲突时只保留预测，跳过该帧入图。Hawkins 上硬投影增加全程误差，因此保留为可选实验项。

### 测量协方差和体素法向一致性

[点到平面加权](../src/super_lio/include/super_lio/lio/scan_matching.h)参考 VINA-SLAM 的 `calcBodyVar`。设斜距为 d、射线与法向夹角为 θ、测距标准差为 σᵣ、角度标准差为 σₐ。将径向和切向协方差投影至单位平面法向，得到附加方差 `σᵣ² cos²θ + d² sin²(σₐ) sin²θ`。配置中的角度在每帧开始时换算为弧度。使用去畸变点相对帧末雷达原点的向量近似射线，保留 Super-LIO 的基础方差及最低 4% 权重。

Hawkins 的这两个参数取自参考项目的 Velodyne 示例，未经设备独立标定。恢复上一轮走廊前端时，把 `range_std_m`、`beam_std_deg` 和 `normal_weight` 设为零，`grazing_noise_m` 设为 `0.015`，并将 `max_correction_per_meter` 改为 `0.03`。

参考 [VINA-SLAM 的法向观测实现](https://github.com/SheepYang666/VINA-SLAM/blob/e0f71d2/src/pipeline/odometry.cpp)，在本项目的 [ScanNormals](../src/super_lio/src/lio/normal_consistency.cpp) 和 [SuperLIO::Observe](../src/super_lio/src/lio/super_lio.cpp) 中实现向量法向一致性约束（VNC）。只使用当前帧和已有局部地图。

1. 从去畸变、尚未体素降采样的当前扫描独立拟合平面。每格至少 6 个点。设协方差特征值从小到大为 λ₀、λ₁、λ₂，要求 λ₀ < 0.0025 m²，λ₀ / λ₁ ≤ 0.12，且 λ₁ − λ₀ ≥ `min_plane_spread_ratio` × λ₂，剔除单线扫描和过厚的面。
2. 在已有 OctVoxMap 中按扫描平面中心查询地图平面，检查点到平面距离和法向夹角。每个扫描格每轮至多贡献一个约束。两条单位法向内积的绝对值需达到 0.7，任一法向正负翻转都不会改变更新。
3. 记扫描法向为 n、地图法向为 m、当前旋转为 R。残差为 `(I − m mᵀ) R n`，在 ESKF 的右乘误差坐标下只更新旋转信息块。令 s 为最小特征值占总方差的比例，权重为 `normal_weight × (1 − s) / (s + 0.01)`。单个法向无法约束绕自身的旋转，平行墙面也不能直接补足沿走廊的平移信息。

局部地图保留 Super-LIO 的点到平面约束和退化判定。没有引入 VINA-SLAM 的滑窗 BA、第二套 IMU 预积分或独立地图。实时日志中的 `VNC planes` 和 `matched` 分别为本帧提取的扫描平面数和最后一轮通过筛选的匹配数。

## 在线后端

[输出修正](../src/super_lio/src/lio/corridor_odometry.cpp)从静止窗口估计陀螺偏置，积分竖直方向角速率，利用后续静止片段更新偏置。再从扫描间惯性速度差估计沿主运动方向的位移修正。在长走廊中，这个修正可能过快接近原有的 3 m 上限。若将这样的估计写入历史，返程时还会再次使用它。

Hawkins 将 `lio/backend/max_correction_per_meter` 设为 `0.035`，要求 `lio/frontend/corridor_tau_s > 0` 才生效。该比例的有效范围为 `[0, 1)`。设为零或省略时，原有惯性修正和空间加权保持不变。将 `corridor_tau_s` 设为零可关闭整个输出修正。

1. 每帧用比例乘以局部位移长度得到上限 `b`。例如行驶 20 cm，附加平移修正最多变化 7 mm。该限制保留航向修正后的运动增量，停车且局部位移为零时保持上一帧偏移。
2. [惯性滤波器](../src/super_lio/include/super_lio/lio/inertial_offset.h)对候选修正增量 `d` 使用伪 Huber 函数的影响函数，实际增量为 `d * b / hypot(b, ||d||)`，当 `b = 0` 时取零。将结果写回滤波器，抑制异常观测连续累积。
3. [空间加权](../src/super_lio/include/super_lio/lio/corridor_pose.h)用上次输出加本帧航向修正后的位移，预测当前所在位置。用预测位置筛选附近的历史观测，保留实测惯性估计作为最小二乘的输入。与预测相差至少 4 m 的惯性估计不会存入历史。最后将平移解投影到以预测位置为中心、半径为 `b` 的球内，限制重访时的突变。

后端只用当前及更早的观测，不回写 ESKF 和局部匹配地图，也不回改已发布的历史位姿。修正受 IMU 频率、标定和姿态误差影响。相邻实测 IMU 间隔超过约 20 ms、位姿间隔超过 200 ms 或修正无效时，在线节点会告警，跳过当帧入图并固定最后有效的世界系变换。局部 LIO 继续运行，重启节点后重新建立修正。离线评测遇到此情况直接报错。

## 复跑与评测

从工作区根目录运行单元测试和十组对照。脚本会启动独立的本地 ROS master，退出时自动关闭。请提供一个尚不存在的输出目录，评分需要 NumPy 和参考轨迹。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin_make run_tests_super_lio -j2
catkin_test_results build/test_results
bag=/path/to/livo.bag
export HAWKINS_REFERENCE=/path/to/ground_truth_path.csv
bash src/super_lio/tools/compare_hawkins.sh "$bag" "build/hawkins_$(date +%s)"
```

[回放器](../src/super_lio/tools/hawkins_replay.cpp)用 `rosbag::View` 读取两个传感器话题，检查逐点时间与 IMU 覆盖，按消息顺序调用和在线节点相同的回调、同步器、ESKF 和地图更新逻辑。它跳过话题发布和 PCD 保存，写出 TUM 轨迹和日志。[评分器](../src/super_lio/tools/score_hawkins.py)最后才打开真值文件，未设置环境变量时使用工作区下的 `SubT_MRS_Hawkins_Long_Corridor_RC/ground_truth_path.csv`。各轨迹插值至共同参考时刻，分别做一次无尺度变化的 SE(3) 拟合，结果保存在 `scores.csv`。轴向指标使用参考起点后 95–125 s 与 150–185 s 内的约 20 s 窗口，将相对位移误差投到参考弦方向。

相对平移误差使用每对位姿起点的 IMU 坐标系计算，无需全局对齐。相对旋转误差为同一对位姿的估计相对旋转与参考相对旋转间的最小旋转角，单位为度。约 1、5、20、60 秒分别对应 5、25、99、297 个参考采样间隔。重访配对仅由参考轨迹选定，要求时间间隔至少 30 秒、位置相距不超过 1 米且互为最近邻。每对只计一次。

## 本机验证结果

使用解码时滤除 0.6 m 内回波的 Hawkins RC2 全程记录，共 2,777 帧扫描、55,957 条 IMU、1,365 个共同参考时刻。默认配置输出 2,731 个位姿，检测到弱方向 792 帧。每帧最后一次迭代都获得了法向匹配，共 153,955 对。回放脚本会检查法向匹配计数是否与开关状态一致。

| 配置 | 位置 RMSE (m) | P95 (m) | 最大误差 (m) | 去程轴向 RMSE (m) | 返程轴向 RMSE (m) |
| --- | ---: | ---: | ---: | ---: | ---: |
| `baseline` 关闭新增算法 | 1.611 | 3.204 | 3.501 | 2.006 | 2.097 |
| `local` 旧前端几何监测，关闭输出修正 | 1.547 | 3.107 | 3.373 | 1.970 | 2.086 |
| `project` 硬投影，关闭输出修正 | 4.689 | 9.604 | 12.016 | 2.961 | 1.671 |
| `unbounded` 克隆时的原有配置 | 0.690 | 1.761 | 2.404 | 1.429 | 1.448 |
| `bounded` 上一轮后端，旧前端，3% | 0.289 | 0.439 | 0.952 | 0.316 | 0.550 |
| `limit_only` 旧前端，单改为 3.5% | 0.318 | 0.529 | 1.019 | 0.139 | 0.437 |
| `uniform` 等权点面匹配，3% | 0.443 | 0.755 | 1.130 | 0.617 | 0.796 |
| `beam` 测量协方差，3% | 0.281 | 0.488 | 0.762 | 0.432 | 0.627 |
| `vnc` 测量协方差和法向约束，3% | 0.274 | 0.475 | 0.678 | 0.420 | 0.581 |
| `corrected` 测量协方差和法向约束，3.5% | 0.249 | 0.365 | 0.710 | 0.201 | 0.391 |

![两种近距裁剪下的全程位置误差](hawkins_backend.png)

使用相同的法向约束和测量协方差时，将限幅从 3% 调到 3.5% 可降低 0.6 m 版本的去程和返程轴向误差，全程位置 RMSE 从 0.274 m 降至 0.249 m，峰值误差从 0.678 m 增至 0.710 m。Hawkins 默认使用 3.5%。

| 近距裁剪 | 配置 | 位置 RMSE (m) | 约 20 s 平移 RMSE (m) | 约 20 s 旋转 RMSE (°) | 447 对重访平移 RMSE (m) |
| --- | --- | ---: | ---: | ---: | ---: |
| 0.6 m | `bounded` | 0.289 | 0.508 | 0.906 | 0.271 |
| 0.6 m | `beam` | 0.281 | 0.489 | 0.779 | 0.253 |
| 0.6 m | `vnc` | 0.274 | 0.466 | 0.766 | 0.246 |
| 0.6 m | `corrected` | 0.249 | 0.455 | 0.766 | 0.248 |
| 2 m | `bounded` | 0.621 | 0.732 | 0.875 | 0.358 |
| 2 m | `uniform` | 0.277 | 0.480 | 0.820 | 0.272 |
| 2 m | `beam` | 0.279 | 0.476 | 0.795 | 0.276 |
| 2 m | `vnc` | 0.274 | 0.473 | 0.782 | 0.268 |
| 2 m | `corrected` | 0.275 | 0.473 | 0.782 | 0.264 |

2 m 版本的主要位置收益来自关闭旧的斜入射惩罚。固定 3% 限幅时，在测量协方差基础上加入法向约束，两种裁剪下的 20 s 旋转误差和全程位置误差均下降。两种裁剪来自同一条记录，且该记录参与了参数选择。

### 本轮修复前后对照

上面的配置对照都使用修复后的滤波器。以下对照固定传感器、外参、前端和后端参数，使用本轮检查前保存的可执行程序和库作为基准。

| 数据和配置 | 修复前位置 RMSE (m) | 修复后位置 RMSE (m) | 位姿数 |
| --- | ---: | ---: | ---: |
| Hawkins 0.6 m 默认 | 0.2533 | 0.2490 | 2,731 |
| Hawkins 2 m 默认 | 0.2768 | 0.2746 | 2,731 |
| M2DGR gate_01 | 0.2749 | 0.2742 | 1,713 |

M2DGR 使用 `M2DGR.yaml`，关闭走廊修正及末端插值。按本机数据集评测脚本将 Handsfree 位姿变换至 Xsens 后做 SE(3) 对齐，结果仅适用于这条记录和这套标定。

部分指标出现回退。Hawkins 2 m 默认配置的峰值位置误差由 0.887 m 增至 0.902 m。0.6 m 下，默认配置的约 1 s 平移 RMSE 从 0.0925 m 增至 0.0936 m，关闭后端的实验性 `project` 全程位置 RMSE 则从 3.095 m 增至 4.689 m。长走廊使用默认的 `monitor` 模式。

### 处理耗时

Release 构建，固定 CPU 2–5，Hawkins 0.6 m 默认配置全程回放。修复前后各运行三次，取每项统计量的中位数。`process_ms` 仅统计产生位姿的 `lio.process()` 调用，包含写入 TUM 的时间，未计入读包、传感器回调、ROS 通信和显示。

| 版本 | 每帧均值 (ms) | 每帧 P95 (ms) |
| --- | ---: | ---: |
| 修复前 | 1.191 | 1.412 |
| 修复后 | 1.104 | 1.332 |

### 在线验证与适用范围

- ROS 1 Noetic 五倍速全程回放，里程计、TF、世界系点云各收到 2,731 帧，时间戳逐帧对应。里程计与离线轨迹逐帧比较的最大位置差小于 1 µm。
- 按原始时间节奏发送开头 9.5 秒，收到 48 帧里程计、48 帧 TF、48 帧点云和 970 条高频 IMU 里程计。模拟连续丢失 10 条 IMU 后仍收到 48 帧里程计和 TF，点云减为 47 帧，并记录修正冻结告警。分片合并得到 12,839 点的 PCD，重定位节点能加载地图并接收带高度的初始位姿。
- 在相同时间窗口额外注入一帧逐点偏移为 100,000 秒的点云，并跳过连续 64 条 IMU。节点丢弃异常扫描，不跨 320 ms 缺口插值或积分。恢复后继续输出，共收到 44 组时间一致的里程计、TF 和点云。缺口期间的运动仍无法估计，走廊修正保持冻结。
- 合成静止重定位使用五个平面和带平移的外参。直接保存与分片保存均通过，最大位置误差 3.45 mm 以内，参考 PCD 内容和修改时间均保持不变。该测试仅覆盖静态配准、初始高度、失败重试和文件保护。
- 此前曾在 NTNU 隧道上用临时回放程序检查 Ouster OS0-128 与 VectorNav 200 Hz IMU，采用其标定外参、0.8 m 盲区和 3% 后端设置。当时输出 3,227 帧，其中 3,005 帧存在弱方向。该记录没有独立位姿真值，未纳入本轮精度对照。
