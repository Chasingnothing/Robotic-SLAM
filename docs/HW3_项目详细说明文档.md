# HW3：激光雷达-惯导里程计算法研究 —— 项目详细说明文档

> **运行环境**：Ubuntu 20.04 / 22.04 + Docker Engine（基于 `docker/Dockerfile` 构建 `hw3_noetic:latest`：ROS 1 Noetic + Gazebo + Velodyne 插件 + Livox-SDK + `evo`）  
> **容器映射**：本地仓库根目录 `Robotic-SLAM/` ↔ 容器内 `/workspace`

---

## 一、选题目标与完成度总览

针对 **HW3：激光雷达-惯导里程计算法研究**，本项目已完成全部基本要求与提高要求（2）Gazebo 仿真环境测试：

| 选题要求 | 实现方案 | 完成与验证状态 |
| :--- | :--- | :--- |
| **1. 掌握 1 个开源 LIO 框架并在开源数据集上完成调试运行** | 选用紧耦合 IEKF + `ikd-Tree` 框架 **FAST-LIO2** | ✅ 已在 `quick_shack.bag`（Livox Avia，50s）与 `campus_small.bag`（Velodyne VLP-16，407s）完整跑通 |
| **2. 解决退化环境问题** | 源码级实现解耦 Hessian 特征值+条件比检测、雅可比与状态子空间投影、`ba`/`grav` 冻结与机体系加速度残差补偿 | ✅ 在 Gazebo 105 m 无特征走廊中，APE RMSE 由 **63.08 m → 3.16 m**（↓**95.0%**），1s RPE 由 **1.124 m → 0.0296 m**（↓**97.4%**） |
| **3. 不能选 LOAM / LeGO-LOAM，需要有 3D 建图** | FAST-LIO2 原生 3D 稠密建图 + 体素先验地图导出 | ✅ 完整导出 `campus_small`（633,375 点）、`quick_shack`（1,737,495 点）及 Gazebo 105 m 走廊 3D 点云地图 |
| **4. 实现基于先验地图的重定位功能** | 自研 C++ ROS 包 **`fast_lio_reloc`**（Scan Context 全局粗定位 + NDT/ICP 精配准 + 退化门控持续跟踪 + RViz `/initialpose`） | ✅ `campus_small.bag` 第 150 s 盲启动 `<1 s` 自动收敛（RMSE **0.0293 m**）；Gazebo 两个盲出生点 0.32 s / 0.84 s 自动重定位 |
| **5. 提高要求（2）：Gazebo 仿真环境下完成上述功能测试** | 自研仿真包 **`hw3_sim`**（差速小车 + VLP-16 + 200 Hz IMU + P3D 真值 + 105 m 走廊世界 + 自动巡航脚本） | ✅ 完成含真值的建图对比、3D 建图对比及未知位姿重定位闭环测试 |

---

## 二、系统总体架构与目录结构

### 2.1 仓库与运行目录树（本地克隆 `Robotic-SLAM/`）

```text
Robotic-SLAM/
├── docker/
│   ├── Dockerfile                     # osrf/ros:noetic-desktop-full + Livox-SDK + velodyne_simulator + evo
│   └── run_container.sh               # 启动持久化容器 hw3_lio（自动挂载仓库，支持 X11 与可选 GPU）
├── catkin_ws/src/
│   ├── livox_ros_driver/              # Livox 驱动消息依赖
│   ├── FAST_LIO/                      # 改进版 FAST-LIO2（源码级退化检测与抑制 + 关键帧导出）
│   ├── fast_lio_reloc/                # 先验地图全局重定位与持续跟踪功能包
│   └── hw3_sim/                       # Gazebo 机器人模型、105m 退化走廊场景、自动控制脚本与 launch
├── datasets/                          # [本地下载/录制，不纳入 Git] 存放 quick_shack.bag、campus_small.bag、gazebo_corridor.bag
├── maps/                              # [本地运行生成，不纳入 Git] 存放各场景关键帧库与 prior_map.pcd
├── results/
│   └── figures/                       # 5 张高分辨率实验对比图（轨迹/特征值/3D建图/重定位输出在本地运行后生成）
├── scripts/
│   ├── gen_world.py                   # 生成 degenerate_corridor.world 的脚本
│   ├── record_gz_bag.sh               # 一键在 Gazebo 中巡航录制带真值的 gazebo_corridor.bag
│   ├── extract_gt_tum.py              # 从 rosbag 提取 /ground_truth/odom 为 TUM 格式
│   ├── save_odom_tum.py               # 实时订阅 nav_msgs/Odometry 存为 TUM
│   ├── save_gt_live_tum.py            # 在线测试时零 Z 偏置录制真值轨迹
│   ├── save_degen_csv.py              # 实时录制 /degeneracy/eigenvalues 与退化标志
│   ├── run_gz_eval.sh                 # 一键运行 Gazebo 基线 vs 改进版对比评测
│   ├── run_gz_reloc_tests.sh          # 一键运行 Gazebo 两个未知出生点重定位测试
│   └── generate_report_plots.py       # 一键绘制实验对比图表
├── docs/
│   ├── HW3_项目详细说明文档.md        # 本文档
│   └── HW3_复现与上手指南.md          # 从零构建与复现实验的操作手册
└── README.md                          # 总览与快速复现入口
```

### 2.2 ROS 节点、话题与 TF 树架构

在建图与定位全流程中，TF 树严格保持 `map -> camera_init -> body` 层级结构：

```text
   [Gazebo / rosbag]
     ├── /velodyne_points (或 /points_raw, /livox/lidar)
     └── /imu/data        (或 /imu_correct, /livox/imu)
            │
            ▼
  [fastlio_mapping (FAST_LIO)]
     ├── 发布 TF: camera_init -> body
     ├── 发布 /Odometry (camera_init -> body)
     ├── 发布 /cloud_registered_body (body 系去畸变点云)
     ├── 发布 /degeneracy/eigenvalues (Float64MultiArray: 8维特征值与权重)
     ├── 发布 /degeneracy/is_degenerate (Bool)
     └── 发布 /degeneracy/direction_marker (Marker: 退化主方向箭头)
            │
            ▼ (重定位模式启用)
  [relocalization_node (fast_lio_reloc)]
     ├── 离线加载 prior_map.pcd + keyframes.txt + kf_*.pcd
     ├── 发布 TF: map -> camera_init (全局漂移校正)
     ├── 发布 /localization/prior_map (latched, map 系)
     ├── 发布 /localization/odometry  (map -> body)
     ├── 发布 /localization/path / /localization/aligned_cloud / /localization/status
     └── 订阅 /initialpose (RViz 手动设初值兜底)
```

---

## 三、核心算法设计与源码级修改明细

### 3.1 退化环境检测与抑制（修改 `FAST_LIO`）

相关源码文件：
- `catkin_ws/src/FAST_LIO/src/laserMapping.cpp`
- `catkin_ws/src/FAST_LIO/src/preprocess.h` 与 `src/preprocess.cpp`

核心机制分为 5 个部分：

1. **解耦平移/旋转信息矩阵的特征值分析**（`h_share_model` 内）：
   - 从点到面测量雅可比 $H_x \in \mathbb{R}^{N\times 12}$ 中分别提取平移雅可比 $J_t = H_{x,:,0:3}$ 与旋转雅可比 $J_r = H_{x,:,3:6}$。
   - 构造信息矩阵 $H_{tt} = J_t^T J_t \in \mathbb{R}^{3\times 3}$、$H_{rr} = J_r^T J_r \in \mathbb{R}^{3\times 3}$，通过 `Eigen::SelfAdjointEigenSolver` 求升序特征值 $\lambda_1 \le \lambda_2 \le \lambda_3$ 与正交特征向量 $V = [v_1, v_2, v_3]$。
2. **双判据平滑权重与雅可比子空间投影**：
   - 同时检查**绝对约束强度** $\lambda_{t,k}$ 与**相对条件比** $\lambda_{t,k} / \lambda_{t,3}$，避免因点云数少或局部几何各向异性误判：
     $$w_{\text{abs},k} = \operatorname{clamp}\!\left(\frac{\lambda_{t,k} - \tau_{\text{low}}}{\tau_{\text{high}} - \tau_{\text{low}}}, 0, 1\right), \quad w_{\text{rat},k} = \operatorname{clamp}\!\left(\frac{\lambda_{t,k}/\lambda_{t,3} - r_{\text{low}}}{r_{\text{high}} - r_{\text{low}}}, 0, 1\right)$$
     $$w_{t,k} = \left(\min(w_{\text{abs},k}, w_{\text{rat},k})\right)^2$$
   - 构造阻尼投影矩阵 $D_t = V_t \operatorname{diag}(w_t) V_t^T$、$D_r = V_r \operatorname{diag}(w_r) V_r^T$，当 `degeneracy/enable == true` 时原地投影 `h_x`（$J_t \leftarrow J_t D_t$，$J_r \leftarrow J_r D_r$）。
3. **状态空间解重映射与机体系加速度残差在线补偿**：
   - 因 `esekfom` 协方差矩阵 $P$ 中存在 `pos / vel / rot / ba` 交叉耦合，仅投影 $J_t$ 仍会通过非对角协方差或残余重力倾角拉偏速度。
   - **非退化期**（`latest_min_weight_t > 0.85`）：利用 LiDAR 观测到的速度修正量在机体系估计残余加速度偏差 `ema_acc_res_body`（EMA 平滑，限幅 `±0.20 m/s²`）。
   - **退化期**（`latest_min_weight_t < 0.99`）：令 $P_{\text{degen}} = I - D_t$，在退化子空间内用经机体系残差补偿后的 IMU 预测替代观测更新，在非退化子空间保留激光更新：
     $$p_{\text{new}} = x_{\text{pred}}.p + \frac{1}{2} (P_{\text{degen}} R_{wb} \bar{a}_{\text{res}})\Delta t^2 + D_t (x_{\text{upd}}.p - x_{\text{pred}}.p)$$
     $$v_{\text{new}} = x_{\text{pred}}.v + (P_{\text{degen}} R_{wb} \bar{a}_{\text{res}})\Delta t + D_t (x_{\text{upd}}.v - x_{\text{pred}}.v)$$
   - **严重退化保护**（`latest_min_weight_t < 0.5`）：冻结 `ba` 和 `grav`（防止不可观测方向污染零偏），并按参数 `degeneracy/skip_map_update_on_severe` 对 `map_incremental()` 执行 1/5 节流（避免完全停更导致长走廊前方 `ikd-Tree` 断层）。
   - **可选轮速退化门控接口**（`degeneracy/use_wheel_odom`，默认 `false`）：订阅 `/wheel_odom`，若启用则在严重退化时直接将轮速投影到 $P_{\text{degen}}$ 替代纯 IMU 速度积分。
4. **Gazebo 瞬时射线去畸变修复**（`preprocess.h` / `preprocess.cpp`）：
   - 增加 `preprocess/disable_fake_deskew`（默认 `false` 不影响实测数据包，仿真 `sim_vlp16.yaml` 设为 `true`），防止 `FAST_LIO` 对 Gazebo 同一仿真步内投射的 `time=0` 全帧点云按偏航角强行做 0–100 ms 虚假插值去畸变。
5. **关键帧与先验地图导出**（`keyframe_save/*`）：
   - 按 `dist_thresh` 与 `angle_thresh` 将去畸变后的点云转换到 **`body`（IMU）坐标系**（与重定位输入 `/cloud_registered_body` 坐标系完全一致），体素滤波（0.20 m）存为 `kf_XXXX.pcd`，并在 `keyframes.txt` 记录位姿；退出时保存全局体素滤波地图 `prior_map.pcd`。

### 3.2 先验地图全局重定位（自研包 `fast_lio_reloc`）

源码文件：
- `catkin_ws/src/fast_lio_reloc/include/fast_lio_reloc/ScanContext.hpp`
- `catkin_ws/src/fast_lio_reloc/src/relocalization_node.cpp`

1. **Scan Context 全局描述符**：
   - 将三维点云编码为 `20 rings × 60 sectors` 的极坐标最大高度矩阵（高度偏置 `+2.0 m` 以兼容地面与负高程结构）。
   - 先用 20 维行均值 Ring-Key 进行快速 L2 检索筛选 Top-K 候选关键帧，再通过列循环移位搜索实现 360° 偏航角不变的余弦距离精匹配。
2. **粗到精联合验证与局部裁剪**：
   - **关键点修复**：将查询点云按 `scan_max_range`（如 38–40 m）裁剪后再配准，确保完全落入 `local_crop_radius`（45–50 m）提取的局部先验子图内，避免远距离点拉高 PCL 误差评分。
   - 对候选位姿（含偏航正反符号校验）依次执行 **NDT（2.0 m 网格）→ ICP**，并用 `KdTreeFLANN` 计算 1.0 m 阈值内的**内点比例（`inlier_ratio >= 0.45`）**与**内点 RMSE（`< 0.38~0.42 m`）**联合判据确认重定位成功。
3. **退化门控持续跟踪**：
   - 后台线程以 `1 / track_period`（约 1.25 Hz）执行局部地图 ICP 微调 `T_map_to_odom`，并过滤突变跳变（`Δtrans < 1.5 m, Δrot < 0.35 rad`）。
   - 当 `/degeneracy/is_degenerate` 为 `true` 时，自动跳过 ICP 更新（发布状态 `"TRACKING_DEGEN_GATED"`），完全依赖前端退化抑制里程计通过无特征走廊，防止平行墙体把全局定位拉漂。

### 3.3 Gazebo 退化走廊仿真环境（自研包 `hw3_sim`）

- **机器人模型**（`urdf/hw3_robot.urdf.xacro`）：两轮差速驱动 + 前后低摩擦万向轮（避免滑动卡顿）+ CPU 射线型 Velodyne VLP-16（`gpu:=false`, 16 线×720 点, `max_range:=40.0 m`, 高斯噪声 `0.025 m`）+ 200 Hz IMU（`gaussianNoise=0.015`）+ 挂载于 `imu_link` 的 50 Hz P3D 真值插件（与 `FAST_LIO` `body` 系零杠杆臂误差）。
- **三段式退化世界**（`worlds/degenerate_corridor.world`，由 `scripts/gen_world.py` 生成）：
  - **Zone A 起始大厅**（$x \in [-10, 16.5], y \in [-8, 6]$）：含非对称圆柱立柱、斜墙与不同高度方箱；
  - **Zone B 105 m 无特征平直封闭走廊**（$x \in [11, 116], y \in [6.0, 10.4]$，高 3.5 m 带封顶）：两端通过侧向门洞分别连接 Zone A（南侧）和 Zone C（北侧），两端封堵堵头墙。结合 40 m 测距上限，机器人进入中段后完全看不到两端封堵墙，构成物理真实的**纯平面秩亏退化**；
  - **Zone C 终点大厅**（$x \in [106, 128], y \in [10.4, 26]$）：含立柱与斜置障碍，供建图闭环与盲出生重定位测试。

---

## 四、实验验证与定量分析

### 4.1 开源数据集验证（`quick_shack.bag` & `campus_small.bag`）

1. **`quick_shack.bag`（Livox Avia，50 s）**：
   - 原版运行输出 487 帧位姿与 1,737,495 点 3D 地图（54 MB）；开启退化处理与关键帧保存后导出 124 帧关键帧与 1.4 MB `prior_map.pcd`，相对原版轨迹 `evo_ape` **Mean = 0.0149 m，RMSE = 0.0349 m**，无任何精度退化。
2. **`campus_small.bag`（LIO-SAM Velodyne VLP-16 + 500 Hz IMU，407 s）**：
   - 全程建图输出 4,040 帧轨迹，导出 **236** 帧关键帧与 `prior_map.pcd`（633,375 点，20 MB）。
   - **盲启动重定位测试**（`rosbag play campus_small.bag -s 150 -u 80`）：从第 150 s（距原点约 94 m、位置 `(-50.66, 79.06, -5.96)`）无初值启动，**< 1.0 s** 自动匹配 `kf=88`（`rmse=0.1844 m`，`inlier=0.99`），后续 80 秒（787 帧）**无对齐**全局 `evo_ape`：
     - **RMSE = 0.0293 m** | Mean = 0.0254 m | Median = 0.0223 m | Max = 0.0942 m

![开源数据集 campus_small 建图与第 150s 盲启动重定位效果](../results/figures/exp1_opensource_map_traj.png)

### 4.2 Gazebo 105 m 退化走廊对比实验（`gazebo_corridor.bag`，217 s）

在同一录制包 `gazebo_corridor.bag`（2,173 帧点云、43,472 帧 IMU、10,869 帧真值）上对比原版与改进版（100% 纯 LIO 模式，`use_wheel_odom = false`）：

| 算法版本 | APE RMSE [m] | APE Mean [m] | APE Median [m] | APE Max [m] | 1s RPE RMSE [m] | 1s RPE Max [m] |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 原版 FAST-LIO2 (Baseline) | 63.08 | 43.37 | 11.74 | 97.85 | 1.1243 | 3.4596 |
| **改进版退化抑制 (Ours, 纯 LIO)** | **3.16** (**↓95.0%**) | **2.40** | **2.23** | **5.04** | **0.0296** (**↓97.4%**) | **0.1858** |

- **轨迹与误差对比**：原版进入走廊中段后因纵向观测丧失及壁面噪声产生反向滑移，轨迹从 $X\approx 54\text{ m}$ 倒退至 $X\approx 5\text{ m}$；改进版全程平滑穿过 105 m 走廊并准确进入 Zone C。

![Gazebo 退化走廊轨迹与 APE 误差对比](../results/figures/exp2_gazebo_degeneracy_comparison.png)

- **特征值与退化检测激活曲线**：在 Zone A 与 Zone C 中最小平移特征值 $\lambda_{t1}$ 保持在 $120\sim 500$（条件比 $\lambda_{t1}/\lambda_{t3} \approx 0.4\sim 0.7$）；进入 Zone B 深走廊后 $\lambda_{t1}$ 骤降至 $12\sim 40$（条件比跌至 $0.01\sim 0.05$），抑制权重 $w_{t1}$ 精准归零并启动状态重映射与残差补偿。

![Hessian 特征值、条件比与抑制权重变化曲线](../results/figures/exp2_eigenvalues_corridor.png)

- **3D 建图结果对比**：原版点云地图中 Zone C 大厅坍塌折返至起点上方（$X \in [-34.1, 89.7]\text{ m}$）；改进版完整重建 Zone A、105 m 走廊与 Zone C（$X \in [-10.0, 127.8]\text{ m}$）。

![Baseline 与改进版 3D 点云建图对比](../results/figures/exp2_3d_map_comparison.png)

### 4.3 Gazebo 未知位姿先验地图自动重定位测试

在无人工设置初值（不使用 `/initialpose`）条件下，从先验地图两个未知位姿冷启动并驱动小车行驶：

| 测试场景 | 出生位姿 `(x, y, yaw)` | 自动收敛耗时 | 匹配关键帧 | 无对齐全局 APE RMSE | SE(3) 对齐跟踪 RMSE |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Spawn 1**（Zone C 驶入走廊） | `(115.0, 17.0, 180°)` | **0.32 s** | `kf=79` (`inlier=1.00`, `rmse=0.0967 m`) | 4.27 m（继承先验地图末端 Z 漂移） | **0.0715 m** (Max 0.2266 m) |
| **Spawn 2**（Zone A 偏移旋转） | `(4.0, -2.5, 90°)` | **0.84 s** | `kf=1` (`inlier=1.00`, `rmse=0.1197 m`) | **0.1723 m** (Max 0.4447 m) | **0.0291 m** (Max 0.0803 m) |

![Gazebo 未知位姿先验地图自动重定位轨迹与误差](../results/figures/exp3_gazebo_relocalization.png)

---

## 五、已知局限性与后续可扩展方向

1. **长距离纯 LIO 走廊的 Z 轴残余漂移**：在 105 m 纯平面走廊中，纯 LIO 改进版在 XY 平面已高度精准，但因持续 50 s 缺少重力俯仰角外部约束，Zone C 末端产生约 `3~4.6 m` 的 Z 轴缓慢抬升（即 `Improved APE RMSE = 3.16 m` 及 Spawn 1 无对齐 `4.27 m` 的主要来源）。若需要进一步将该误差压至 `< 0.5 m`，可在仿真中开启 `/wheel_odom` 与 `degeneracy/use_wheel_odom:=true`。
2. **真机数据包接入**：目前已完成开源数据 + Gazebo 仿真全链路验证；若后续实验室提供轮式/四足真机 rosbag，只需新增一份 YAML 配置文件（修改话题名、雷达类型、`timestamp_unit` 及 IMU-LiDAR 外参）即可直接复用整套退化处理与重定位管线。
