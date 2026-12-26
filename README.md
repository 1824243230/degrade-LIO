<div align="center">
  <h1>degrade-LIO</h1>
  <p>基于 Super-LIO 的 ROS 1 激光惯性里程计，面向长走廊等几何退化场景。</p>
  <p>上游论文 <i>Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System with a Compact Mapping Strategy</i> 发表于 IEEE RA-L 2026。</p>
  <br>

  [![Code](https://img.shields.io/badge/GitHub-181717?style=flat-square&logo=github&logoWidth=16)](https://github.com/Liansheng-Wang/Super-LIO.git) [![arXiv](https://img.shields.io/badge/arXiv-blue?logo=arxiv&color=%23B31B1B)](https://arxiv.org/abs/2509.05723) [![IEEE](https://img.shields.io/badge/RAL2026-004088.svg)](https://ieeexplore.ieee.org/document/11347459) [![Bilibili](https://img.shields.io/badge/Bilibili-00A1D6?style=flat-square&logo=bilibili&logoColor=white&logoWidth=16)](https://www.bilibili.com/video/BV11wBeBYEp6) [![YouTube](https://img.shields.io/badge/YouTube-FF0000?style=flat-square&logo=youtube&logoColor=white&logoWidth=16)](https://youtu.be/m9-hl8s5DDw)
</div>

## Overview

<p align="center">
  <img src="docs/system_overview.png" width="95%">
</p>

Super-LIO is a robust and efficient LiDAR–Inertial Odometry (LIO) system designed for real-time and large-scale autonomous navigation. It introduces a compact and structured mapping strategy that enables predictable correspondence search and stable state estimation. The system is validated through extensive real-world experiments and comparisons with state-of-the-art methods, which demonstrates that Super-LIO not only achieves **excellent accuracy** but also maintains **lower resource consumption** and realizes a nearly **1.2–4× higher real-time processing speed**⚡.


**Contributors**: [Liansheng Wang](https://github.com/Liansheng-Wang), [Xinke Zhang](https://github.com/PSQzzzxk), [Chenhui Li](https://github.com/kermitLHH), [Dongjiao He](https://github.com/Joanna-HE), [Yihan pan](https://github.com/pyh3552), Jianjun Yi.


## ROS 1 Noetic 快速开始

从 GitHub 获取工作区。传感器数据包和评测真值需另行准备。

```bash
git clone https://github.com/1824243230/degrade-LIO.git
cd degrade-LIO
```

在 Ubuntu 20.04 的 Noetic 环境中使用 catkin 和 C++17。工作区包含 `basic`、`super_lio` 两个包，以及用于接收 Livox 自定义点云的 ROS 1 消息头文件。请在工作区根目录运行。

```bash
source /opt/ros/noetic/setup.bash
sudo apt install libeigen3-dev libpcl-dev libgoogle-glog-dev libgflags-dev libtbb-dev libgtest-dev \
  ros-noetic-pcl-conversions ros-noetic-tf2-ros ros-noetic-rosbag ros-noetic-rviz python3-numpy python3-nose python3-yaml libyaml-cpp-dev ros-noetic-gtsam
catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON
source devel/setup.bash
catkin_make run_tests_super_lio -j2
catkin_test_results build/test_results
```

### 目录与开发入口

`src/` 仅包含 catkin 工作区入口和两个 ROS 1 包。`basic` 提供数学、缓冲区和日志等公共组件。`super_lio` 包含里程计、重定位与可选回环后端。`references/SC_PGO` 和 `references/VINA-SLAM` 是独立的参考仓库，构建无需下载它们。

| `src/super_lio/` 下的目录 | 开发用途 |
|---|---|
| [include/super_lio/](src/super_lio/include/super_lio) | 按模块存放头文件，包内统一从 `super_lio/` 引用。体素地图与滤波器在 `mapping/` 下 |
| [src/apps/](src/super_lio/src/apps) | 三个 ROS 节点入口及共用启动逻辑 |
| [src/lio/](src/super_lio/src/lio) 和 [src/loop/](src/super_lio/src/loop) | 里程计、抗退化、重定位和回环优化实现 |
| [src/ros/](src/super_lio/src/ros) 和 [msg/](src/super_lio/msg) | ROS 1 传感器接入、发布与消息定义 |
| [config/](src/super_lio/config)、[launch/](src/super_lio/launch)、[rviz/](src/super_lio/rviz) | 参数、启动文件和可视化配置 |
| [test/](src/super_lio/test) | `lio/` 和 `loop/` 下的 C++ 单元测试，以及 Python 评分测试 |
| [tools/](src/super_lio/tools) | 数据回放、指标计算、话题核验与对照实验。回放程序由 `CATKIN_ENABLE_TESTING=ON` 启用，实验脚本使用 `devel/lib/super_lio/` 下的可执行文件 |
| [third_party/](src/super_lio/third_party) | `include/` 下是 Livox 消息和哈希表头文件，`registration/` 下是离线配准依赖 |

迁移外部 C++ 调用时，把 `#include "lio/super_lio.h"` 改成 `#include "super_lio/lio/super_lio.h"`。原来的 `common/`、`ros/` 头文件也增加 `super_lio/` 前缀，`OctVoxMap/` 对应 `super_lio/mapping/`。回放和评分命令改用 `src/super_lio/tools/`。

### Hawkins 长走廊

[Hawkins 配置](src/super_lio/config/Hawkins.yaml)适用于 VLP-16 和 200 Hz IMU，支持静止初始化、自适应平面匹配、弱方向检测、惯性轨迹修正及 VINA-SLAM 的法向一致性约束。其他配置默认关闭这些选项。详见[输入格式、参数与对照评测](docs/hawkins.md)。

将 `lio/frontend/normal_weight` 设为零可关闭法向约束，将 `lio/backend/max_correction_per_meter` 设为零可恢复原有惯性修正。

```bash
roslaunch super_lio Hawkins.launch
```

在另一终端播放已解码的传感器数据。节点使用 `/velodyne_points` 和 `/imu/data`，输出 `/lio/odom`、`/lio/path`、`/lio/cloud_world` 和 `world → imu` 的 TF。

```bash
source /opt/ros/noetic/setup.bash
rosbag play /path/to/livo.bag --topics /velodyne_points /imu/data
```

使用原始包 `raw_data_core_2023-07-25-03-01-44.bag` 时，需先用 VLP-16 解码器将 `/velodyne_packets` 转换为 `/velodyne_points`。在这条 579 米的走廊路线上，1 倍速与 2 倍速回放的前端、在线回环和最终优化轨迹 ATE RMSE 分别为 0.2490、0.2644 和 0.2484 米。详见[原包实测报告](docs/hawkins_raw_performance.pdf)和[逐组指标](docs/hawkins_raw_metrics.csv)。

### Scan Context 回环与 iSAM2 全局优化

使用 [SC_PGO.launch](src/super_lio/launch/SC_PGO.launch) 同时启动 LIO 与独立回环进程。构建时优先使用工作区 `src/super_lio/third_party/registration` 的离线依赖。通过 `-DSUPER_LIO_WITH_LOOP=ON` 可显式开启，也支持已安装的 KISS-Matcher 和 small_gicp。只使用前端时可设为 `OFF`，继续使用原来的 `Hawkins.launch`。

```bash
source devel/setup.bash
roslaunch super_lio SC_PGO.launch output_dir:="$PWD/build/pgo_$(date +%s)" save_map:=true
```

回环节点发布 `/lio/pgo/odom`、`/lio/pgo/path`、`/lio/pgo/map` 和 `map → world`。退出时保存全局地图、原始里程计、在线输出、最终优化轨迹及配准记录。[实验对照和复现方法](docs/loop_closure.md) 区分了实时定位误差和优化历史轨迹的误差。

### 其他雷达与重定位

从 [launch 目录](src/super_lio/launch)选择对应雷达的启动文件。例如，使用 Livox MID-360 时先启动传感器驱动，再运行以下命令。

```bash
roslaunch super_lio Livox_mid360.launch
```

所有启动文件支持 `rviz:=true` 或 `rviz:=false`，可用 `params_file:=/absolute/path/to/config.yaml` 指定配置。参数加载到节点私有命名空间的 `lio/` 下。

重定位前，请在[重定位配置](src/super_lio/config/relocation.yaml)中指定已有的 PCD 地图和传感器外参。`lio/map/save_map_dir` 可填绝对目录，默认的 `map` 位于 `src/super_lio` 下。启动后可在 RViz 中通过 **2D Pose Estimate** 发送初始位姿。节点使用 `/initialpose` 中的实际高度，二维工具通常给出零高度。

启用 `lio/map/save_map` 时，正数 `save_interval` 表示按扫描帧数分片，每次运行使用独立的 `PCD` 子目录，退出时合并。非正值表示直接保存整图。两种模式都遵循 `if_filter`，开启时按 `ds_size` 对最终地图做体素滤波。写完临时文件后才替换目标文件。重定位结果在原文件名之前加 `relocated_`，保留输入地图。

### 时间同步与故障恢复

- `lio/sensor/enable_downsample: false` 保留去畸变后的所有点用于匹配。预处理阶段的 `filter_rate` 和距离裁剪仍然生效。
- `lio/sensor/max_point_offset_s` 限制单点相对扫描起点的时间偏移绝对值，默认 1 秒。超过上限时丢弃该帧，请检查逐点时间单位。同步队列最多缓存 64 帧扫描和 4,096 条 IMU，溢出时丢弃最早的数据并告警。
- 若 IMU 中断超过 200 ms，节点跳过跨缺口的扫描，从恢复后的新边界继续积分。缺失期间的运动无法还原，若设备发生明显移动，应重新初始化或重定位。Hawkins 的走廊修正有更严格的连续性要求，详见[修正和异常处理](docs/hawkins.md)。
- `lio/kf/kf_align_gravity` 默认为真。关闭后保持初始倾角所在的坐标系，并将重力向量变换到该坐标系。走廊惯性修正要求开启重力对齐。

```bash
roslaunch super_lio relocation.launch
```

## Datasets
<p align="center">
  <img src="docs/datasets_compressed.png" width="95%">
</p>

Super-LIO is evaluated on multiple real-world datasets covering diverse environments,
including indoor, outdoor, and large-scale scenes.

> **TODO**: Dataset download links and detailed descriptions will be provided in the future.


---

## Publications

If your like our projects, please cite us and support us with a star 🌟.
We kindly recommend to cite [our paper](https://ieeexplore.ieee.org/document/11347459) if you find this library useful:

```latex
@article{wang2026superlio,
  title   = {Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System with a Compact Mapping Strategy},
  author  = {Wang, Liansheng and Zhang, Xinke and Li, Chenhui and He, Dongjiao and Pan, Yihan and Yi, Jianjun},
  journal = {IEEE Robotics and Automation Letters},
  year    = {2026},
  volume  = {11},
  number  = {3},
  pages   = {2666--2673},
  doi     = {10.1109/LRA.2026.3653372}
}
```
