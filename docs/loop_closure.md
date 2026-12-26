# ROS 1 回环后端实测

**结论**　保留现有走廊修正和本地里程计。使用回环修正历史轨迹与全局地图。在 Hawkins 同一路线的两种量程下，全程优化将最大位置误差分别降低了 8.23% 和 9.57%，但在线位置误差的均方根分别增加了 6.16% 和 9.16%。局部控制继续使用 `/lio/odom`。

[逐组指标 CSV](loop_metrics.csv) 包含 12 组实验。下表的轨迹误差为平移 ATE RMSE，单位为米，数值越小越好。变化率以未四舍五入的 LIO 数值为基准。

| 原始记录 | 有效帧 | LIO | 在线 PGO | 全程优化 | 全程变化 | 回环超限 / 接受 |
|---|---:|---:|---:|---:|---:|---:|
| Hawkins，最小量程 0.6 m | 2,731 | 0.249024 | 0.264372 | 0.248379 | −0.26% | 0 / 18 |
| Hawkins，最小量程 2 m | 2,731 | 0.274639 | 0.299782 | 0.267971 | −2.43% | 0 / 21 |
| M2DGR Gate_01 | 1,713 | 0.274229 | 0.274328 | 0.273912 | −0.12% | 0 / 2 |

- LIO 为启用本项目原有配置、尚未加回环的位姿。缓存导出前后三组前端 TUM 文件的 SHA-256 分别一致。
- 在线 PGO 只使用当前时刻已确认的回环，保存每次发布时的位姿。全程优化使用最后一次 iSAM2 估计，按时间在关键帧间插值全局修正，保留原始帧率。在线误差和最终误差均在结束后统一评分。
- 三组记录的 41 条约束均在真值覆盖范围内。将测量的相对位姿与对应真值比较，平移误差大于 1 m 或旋转误差大于 10° 记为超限。该指标只评估已接受的边，无法推断召回率或未知路线的误检率。

![同一路线中原始数据与人工漂移的逐时刻误差，图例为全程 ATE RMSE](loop_performance.png)

图中竖线对应已接受约束的当前关键帧时间。实际确认还需等待子地图和后续匹配。每条轨迹单独做一次刚体对齐，因此即使在线修正尚未开始，图中对齐后的误差也可能有差别。

## 误差分布与回环质量

| 原始记录 | 位置 P95，LIO → 最终 (m) | 最大位置误差，LIO → 最终 (m) | 20 s 相对平移 RMSE，LIO → 最终 (m) | 重访相对平移 RMSE，LIO → 最终 (m) |
|---|---:|---:|---:|---:|
| Hawkins 0.6 m | 0.3646 → 0.3691 | 0.7099 → 0.6515 | 0.4554 → 0.4428 | 0.2480 → 0.2424 |
| Hawkins 2 m | 0.4314 → 0.4552 | 0.9022 → 0.8159 | 0.4728 → 0.4568 | 0.2642 → 0.2482 |
| Gate_01 | 0.3921 → 0.3922 | 0.4472 → 0.4469 | — | — |

两组走廊的重访误差下降，位置误差 P95 同时上升。回环对轨迹不同区段的作用并不均匀。

| 原始记录 | 关键帧 | 检索候选 | 尝试配准 | 接受 | 含弱方向 | 约束平移 RMSE / 最大 (m) | 约束旋转 RMSE / 最大 (°) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Hawkins 0.6 m | 514 | 1,224 | 281 | 18 | 11 | 0.250 / 0.453 | 1.03 / 2.43 |
| Hawkins 2 m | 509 | 1,194 | 253 | 21 | 15 | 0.255 / 0.573 | 1.45 / 4.28 |
| Gate_01 | 138 | 187 | 35 | 2 | 2 | 0.199 / 0.249 | 7.73 / 9.82 |

Hawkins 的两份数据来自同一段 RC2 采集，改变了解码时的最近距离阈值，并参与过参数选择。它们不能当作两条独立测试路线。各用 1,365 个共同真值时刻插值，分别做 SE(3) 对齐，不拟合尺度。重访指标用真值选出相隔至少 30 秒、相距不超过 1 m、互为最近邻的 447 对时刻，按起点机体系计算相对误差。

Gate_01 使用标定外参将估计位置换算到 Xsens 原点，按最近时间匹配，上限为 10 ms。回环评分将 ECEF 位置转到局部 ENU，假设参考姿态使用 ENU，并将参考位姿换算到 Handsfree IMU。该组仅两条约束，最大角误差 9.82° 接近阈值，旋转结论受参考航向和坐标系假设影响。

## 消融与漂移压力测试

**回环权重**　保留相同的检索、配准、退化拒绝和 Huber 核，固定权重组只关闭弱方向信息衰减。原始记录上固定权重的最终 ATE 略小，两者差异为 0.11 至 0.47 mm。当前数据没有证明方向降权能稳定提升精度。

| 原始记录 | 固定权重在线 (m) | 退化感知在线 (m) | 固定权重最终 (m) | 退化感知最终 (m) |
|---|---:|---:|---:|---:|
| Hawkins 0.6 m | 0.260266 | 0.264372 | 0.247909 | 0.248379 |
| Hawkins 2 m | 0.288612 | 0.299782 | 0.267863 | 0.267971 |
| Gate_01 | 0.274320 | 0.274328 | 0.273554 | 0.273912 |

**关闭走廊修正**　把 `corridor_tau_s` 和 `max_correction_per_meter` 均设为 0 后，Hawkins 0.6 m 的 ATE 从 1.719076 m 变为 1.718604 m，2 m 从 1.708735 m 变为 1.709868 m。后者 21 条回环中有 1 条平移误差达 1.145 m。仅靠回环难以消除往返两段共同存在的里程偏差。

**人工注入漂移**　保持点云、姿态与真值不变，只给输入里程计的世界坐标 x 分量叠加每秒 0.005 m 的线性偏移，末帧累计约 1.377 m。下表只反映该构造误差下的恢复能力，不能用作实测原始轨迹的改善幅度。

| Hawkins | 注入后输入 (m) | 退化感知在线 (m) | 固定权重最终 (m) | 退化感知最终 (m) | 退化感知最终变化 | 超限 / 接受 |
|---|---:|---:|---:|---:|---:|---:|
| 0.6 m | 0.493829 | 0.393286 | 0.253986 | 0.248304 | −49.72% | 0 / 18 |
| 2 m | 0.511253 | 0.359437 | 0.276713 | 0.276909 | −45.84% | 0 / 20 |

## 计算开销与在线验证

CPU 为 Intel Core i7-14700HX。使用 Release 构建，KISS-Matcher 0.3.0、small_gicp 1.0.1、GTSAM 4.2.0。各组运行在分开的 CPU 集合，OpenMP 与 OpenBLAS 均为单线程。表中为首轮离线计时。后端均摊时间包括末尾补检，排除缓存读写、地图导出、ROS 通信和评分。关键帧列只统计生成关键帧的调用。前端计时包括写入缓存的输出逻辑，排除 bag 读取与传感器解码。

| 原始记录 | 前端平均 (ms/帧) | 后端平均 (ms/帧) | 后端关键帧 P95 (ms) | 后端关键帧最大 (ms) |
|---|---:|---:|---:|---:|
| Hawkins 0.6 m | 1.34 | 8.07 | 145.64 | 271.53 |
| Hawkins 2 m | 0.95 | 6.81 | 138.91 | 181.78 |
| Gate_01 | 8.42 | 8.52 | 754.03 | 888.88 |

- 对原始数据的六组权重对照、人工漂移的四组权重对照各重复一次。每组的四个 TUM 文件逐字节一致，回环帧对一致。两次均摊计时见结果包中 `repeat.csv`。
- ROS 1 Noetic 安装版双倍速完整播放 Hawkins 0.6 m。相对初始化后 2,731 帧基线，前端里程计、回环里程计、两段 TF 分别收到 2,731 帧，时间戳逐帧对应。TF 链与全局里程计的最大位置差为 6.86 × 10⁻¹² m。在线及最终轨迹与离线回放的位置差均小于 10⁻⁶ m。导出 514 个关键帧和 121,534 个有限 XYZ 地图点。
- 该测试验证了单次回放的输出完整性。后端在关键帧上可能排队，尤其是 Gate_01。未测端到端延迟上界，也未在 Gate_01 上做双倍速 ROS 验证。
- 16 个 CTest 测试套件通过，XML 中有 95 个不同的测试用例，失败和跳过均为 0。

## 实现与限制

[默认参数](../src/super_lio/config/loop.yaml) · [回环流程](../src/super_lio/src/loop/backend.cpp) · [精配准与退化检测](../src/super_lio/src/loop/registration.cpp) · [位姿图](../src/super_lio/src/loop/pose_graph.cpp)

1. 前端通过 `/lio/body/cloud_pose` 同步发送去畸变的 IMU 系点云和位姿。仅对允许建图的帧发送，且仅在有订阅时序列化。独立的 ROS 1 进程处理回环，不向 ESKF 写回全局修正。
2. 平移 1 m、转动 20° 或间隔 4 s 时取关键帧。Scan Context 对重力对齐后的点云建立 20 × 60 描述子。排除最近 30 s，先筛选空间可行的候选，再用环键和扇区循环相似度保留至多 5 个。根据描述子和距离排序，每次最多配准 2 对。默认有效搜索半径为 min(8, 3 + 2) = 5 m，限制了大漂移后的召回能力。
3. 使用中心关键帧及前后各一帧构建子地图，通常延迟一个关键帧检查。KISS-Matcher 不使用里程计初值，至少需要 6 个内点。将粗配准与预测相对旋转比较，差值超过 45° 时拒绝，允许真实反向重访。small_gicp 做 GICP 精配准，要求 0.35 m 内双向重叠率均至少 45%，合并内点 RMSE 不超过 0.18 m。测量平移上限 3 m，相对预测的差异上限 2 m 和 15°。
4. 用 0.02 rad 和 0.08 m 的标称标准差归一化 GICP Hessian。相对最大特征值小于 0.01 的方向降低信息权重，有三个或更多弱方向时拒绝。七个关键帧内需另有一对匹配支持该约束，两次重访在各自区段的子地图不能共用帧。用两段短里程计转移相对变换后，差异须在 0.45 m 和 5° 内。相邻已接受回环至少相隔 5 m 行程。
5. iSAM2 包含首帧先验、原始里程计相对约束和带 Huber 核的回环约束。回环因子按历史帧、当前帧排列，测量将当前帧点变换到历史帧。前端发布 `world → imu`，后端发布 `map → world`、`/lio/pgo/odom`、`/lio/pgo/path` 和按需生成的 `/lio/pgo/map`。停止节点时补检尾部子地图，再导出历史轨迹。默认三组记录的所有回环均在运行期间接受。

## 复现

在工作区根目录执行。先按 [README](../README.md) 安装依赖。本机使用 `src/super_lio/third_party/registration` 下的离线依赖和工作区内 `.deps/gtsam/opt/ros/noetic` 的 GTSAM。也可用系统安装的 GTSAM。两个参考仓库单独放在 `references/` 下，不参与 catkin 构建。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j3 \
  -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON -DSUPER_LIO_WITH_LOOP=ON
source devel/setup.bash
catkin_make run_tests_super_lio -j3
(cd build && ctest --output-on-failure)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
data="$PWD/dataset"
base="$data/Long_Corridor_Rosbag"
t=src/super_lio/tools
cfg=src/super_lio/config
d="$(mktemp -d "$PWD/build/pgo.XXXXXX")"
for range in 0.6m 2m; do
  bag="$base/prepared/min_range_$range/livo.bag"
  /usr/bin/python3 -B "$t/capture_loop_frames.py" "$cfg/Hawkins.yaml" "$bag" "$d/$range"
  /usr/bin/python3 -B "$t/benchmark_loop.py" "$d/$range.lioframes" \
    "$base/ground_truth_path.csv" "$d/results_$range" --fixed --drift
done
/usr/bin/python3 -B "$t/capture_loop_frames.py" "$cfg/M2DGR.yaml" \
  "$data/gate/gate_01_livo.bag" "$d/gate"
/usr/bin/python3 -B "$t/benchmark_loop.py" "$d/gate.lioframes" \
  "$data/gate/gate_01.txt" "$d/results_gate" --fixed \
  --gate-calibration "$data/gate/calibration.yaml"
```

`capture_loop_frames.py` 为每次回放启动独立的本机 ROS master。缓存只保存点云和估计位姿。所有变体估计完成后，`benchmark_loop.py` 才会读真值。要复现关闭走廊修正的消融，复制 Hawkins 配置并将上述两项设为 0，使用新前缀重新捕获数据，再运行不带 `--fixed --drift` 的评测。

在另一终端加载工作区后启动节点，输出路径必须尚不存在。已有 LIO 运行时可加 `frontend:=false` 单独启动后端。

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch super_lio SC_PGO.launch output_dir:="$PWD/build/ros_pgo_$(date +%s)" save_map:=true
```

在第一个终端运行话题检查，脚本会自行播放 bag。等检查通过后，在启动节点的终端按 Ctrl+C 保存结果。

```bash
/usr/bin/python3 -B "$t/check_pgo_topics.py" \
  "$base/prepared/min_range_0.6m/livo.bag" "$d/0.6m.tum" --rate 2
```

`lio.tum`、`online.tum`、`optimized.tum` 分别对应输入、在线、最终全帧轨迹，`keyframes.tum` 为优化后的关键帧。`attempts.csv` 含配准方向、拒绝原因和耗时，`scores.csv`、`loops.json` 和 `stats.csv` 是离线评测输出。汇总中的 `h06`、`h2`、`gate` 对应表格中的三组原始记录。`adaptive` 与 `fixed` 分别表示开启和关闭方向降权，`drift` 和 `drift_fixed` 为注入漂移后的相应对照，`corridor_off` 代表关闭前端的走廊修正。
