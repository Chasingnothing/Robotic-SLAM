# HW3：基于 FAST-LIO2 的激光雷达-惯导里程计退化处理、先验地图重定位与 Gazebo 仿真验证

## 1. 环境与目录结构

运行环境采用 **Docker (`hw3_noetic:latest`) + ROS 1 Noetic**（自动适配 NVIDIA GPU 透传或 CPU 纯软件模式），将仓库根目录挂载至容器内 `/workspace`：

```text
Robotic-SLAM/
├── docker/
│   ├── Dockerfile                  # ROS Noetic + Gazebo/Velodyne 插件 + Livox-SDK + evo
│   └── run_container.sh            # 一键启动持久化容器 hw3_lio（自动挂载仓库，支持 X11 与可选 GPU）
├── catkin_ws/src/
│   ├── FAST_LIO/                   # 改进版 FAST-LIO2（源码级退化处理 + 关键帧/先验地图导出）
│   ├── fast_lio_reloc/             # 基于先验地图的全局重定位与退化门控跟踪功能包
│   ├── hw3_sim/                    # Gazebo 3D 激光-IMU 仿真机器人 + 105m 退化走廊场景 + 自动驾驶脚本
│   └── livox_ros_driver/           # Livox 驱动消息定义依赖
├── docs/
│   ├── HW3_项目详细说明文档.md     # 系统架构、算法原理、实验分析与定量指标
│   └── HW3_复现与上手指南.md       # 从零搭建 Docker 环境到完整复现实验的详细手册
├── results/figures/                # 5 张高分辨率实验对比与分析图表
├── scripts/                        # Gazebo 录包、退化评测、重定位测试与绘图脚本
├── datasets/                       # [本地运行目录，不入库] 存放开源/仿真 rosbag
└── maps/                           # [本地运行目录，不入库] 存放建图导出的关键帧与 prior_map.pcd
```

---

## 2. 核心算法设计与源码修改

### 2.1 FAST-LIO2 退化环境检测与抑制（`FAST_LIO/src/laserMapping.cpp` & `preprocess.cpp`）
1. **解耦平移/旋转信息矩阵特征值分析**：在 IEKF 观测模型 `h_share_model` 中，由点到面雅可比构造 $H_{tt} = J_t^T J_t \in \mathbb{R}^{3\times 3}$ 与 $H_{rr} = J_r^T J_r \in \mathbb{R}^{3\times 3}$ 并进行特征值分解，实时监测最小特征值 $\lambda_{t1}$ 与条件比 $\lambda_{t1}/\lambda_{t3}$。
2. **双指标平滑权重与雅可比子空间投影**：结合绝对阈值（`trans_eig_low / high`）与比例阈值（`trans_ratio_low / high`）计算各特征轴抑制权重 $w_k \in [0, 1]$，构造投影矩阵 $D_t = V_t \operatorname{diag}(w_t) V_t^T$ 对观测雅可比进行子空间投影。
3. **状态空间解重映射与机体系加速度残差在线标定**：
   - 在退化帧中冻结零偏 $b_a$ 与重力向量 `grav` 的更新，防止无观测自由度污染滤波器状态；
   - 在非退化帧中实时估计机体系加速度残差 `ema_acc_res_body`，进入退化子空间 $P_{\text{degen}} = I - D_t$ 时补偿重力微小倾角残差；
   - 对严重退化帧节流 `ikd-Tree` 地图增量更新，并实时发布 `/degeneracy/eigenvalues`、`/degeneracy/is_degenerate`、`/degeneracy/direction_marker`。
4. **瞬时射线仿真去畸变开关（`preprocess/disable_fake_deskew`）**：针对 Gazebo `libgazebo_ros_velodyne_laser.so` 瞬时全帧扫描（`time = 0`）关闭虚假偏航插值去畸变，消除 90° 急转弯处的点云扭曲。

### 2.2 基于先验地图的重定位（`fast_lio_reloc`）
1. **离线关键帧与先验地图构建**：FAST-LIO2 建图同时按距离/角度阈值导出体素降采样 `body` 帧关键帧 `kf_XXXX.pcd`、`keyframes.txt` 与全局 `prior_map.pcd`。
2. **Scan Context + NDT/ICP 粗到精全局自动重定位（`ScanContext.hpp`, `relocalization_node.cpp`）**：
   - 20×60 极坐标高度描述符，利用 Ring-Key 快速检索 Top-K 候选关键帧并通过列循环移位实现 360° 偏航角不变匹配；
   - 裁剪扫描点云至局部地图半径内，依次通过 NDT 与 ICP 精配准，联合内点比例（`inlier_ratio >= 0.45`）与内点 RMSE 判定全局收敛，计算 `T_map_to_odom` 并发布 `map -> camera_init` TF 与 `/localization/odometry`（同时支持 RViz `/initialpose` 手动重触发）。
3. **退化门控持续跟踪**：后台线程周期性执行局部地图 ICP 修正漂移；当订阅到 `/degeneracy/is_degenerate == true` 时自动跳过地图修正，避免退化走廊几何拉偏全局定位。

---

## 3. 实验定量结果汇总

### 3.1 开源数据集验证（`quick_shack.bag` & `campus_small.bag`）
| 实验项目 | 数据集 | 关键指标 | 结果 |
| :--- | :--- | :--- | :--- |
| 基线建图与退化开关回归 | `quick_shack.bag` (Livox Avia) | 改进版 vs 原版 APE | Mean = **0.0149 m**, RMSE = **0.0349 m** |
| 全校园建图与先验地图导出 | `campus_small.bag` (VLP-16, 407s) | 关键帧 / 先验点云 | **236** keyframes / **633,375** pts |
| 盲启动全局重定位 (`-s 150s`) | `campus_small.bag` (距原点 ~94m) | 自动收敛 / 无对齐 APE | **< 1.0 s** 匹配 `kf=88`, **RMSE = 0.0293 m** (Max 0.0942 m) |

### 3.2 Gazebo 退化走廊对比实验（Zone A → 105m 无特征走廊 Zone B → Zone C）
| 算法版本 | APE RMSE [m] | APE Mean [m] | APE Max [m] | 1s RPE RMSE [m] | 建图效果 |
| :--- | :---: | :---: | :---: | :---: | :--- |
| 原版 FAST-LIO2 (Baseline) | 63.08 | 43.37 | 97.85 | 1.1243 | 走廊严重压缩并倒滑，地图重影错乱 |
| **退化抑制 FAST-LIO2 (Ours, 纯 LIO)** | **3.16** (**↓95.0%**) | **2.40** | **5.04** | **0.0296** (**↓97.4%**) | 完整重建 105m 走廊与两端的 3D 大厅 |

### 3.3 Gazebo 未知位姿先验地图自动重定位（无人工点选初值）
| 测试场景 | 出生位姿 (x, y, yaw) | 自动收敛耗时 | 匹配关键帧 | 无对齐全局 APE RMSE | SE(3) 局部跟踪 RMSE |
| :--- | :--- | :---: | :---: | :---: | :---: |
| Spawn 1 (Zone C 驶入退化走廊) | `(115.0, 17.0, 180°)` | **0.32 s** | `kf=79` (inlier=1.00) | 4.27 m（匹配先验地图局部） | **0.0715 m** |
| Spawn 2 (Zone A 偏移旋转) | `(4.0, -2.5, 90°)` | **0.84 s** | `kf=1` (inlier=1.00) | **0.1723 m** | **0.0291 m** |

---

## 4. 快速复现指南（本地 Docker 一键部署）

> 前提：Ubuntu 20.04/22.04（或支持 Docker + X11 的 Linux 环境），已安装 Docker Engine。NVIDIA GPU 为**可选**（仿真雷达采用 CPU 射线插件 `gpu:=false`，无独显笔记本亦可完整复现）。

### 4.1 克隆仓库、构建镜像与编译工作空间
```bash
git clone https://github.com/Chasingnothing/Robotic-SLAM.git
cd Robotic-SLAM

# 1. 构建 ROS Noetic + Gazebo + evo Docker 镜像（如需走本机代理可追加 --network=host --build-arg HTTP_PROXY=...）
docker build -t hw3_noetic:latest -f docker/Dockerfile docker

# 2. 启动持久化容器（自动将当前仓库挂载至容器 /workspace）
chmod +x docker/run_container.sh scripts/*.sh
./docker/run_container.sh

# 3. 编译 ROS 工作空间
docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && cd /workspace/catkin_ws && catkin_make -j\$(nproc)"
```

### 4.2 零外部数据复现：Gazebo 退化走廊全流程（无头模式）
```bash
# Step 1：启动 Gazebo 无人值守巡航并录制带真值的 gazebo_corridor.bag（约 3.5 分钟）
docker exec -it hw3_lio /workspace/scripts/record_gz_bag.sh

# Step 2：运行 Baseline vs 改进版退化对比评测，并导出 Gazebo 先验地图
docker exec -it hw3_lio /workspace/scripts/run_gz_eval.sh

# Step 3：运行两个未知出生点（Zone C / Zone A）自动重定位测试
docker exec -it hw3_lio /workspace/scripts/run_gz_reloc_tests.sh

# Step 4：生成实验对比图至 results/figures/
docker exec -it hw3_lio python3 /workspace/scripts/generate_report_plots.py
```

### 4.3 开源数据集复现（`quick_shack.bag` & `campus_small.bag`）
两个开源数据集可通过容器内预装的 `gdown` 直接拉取，下载命令与建图/盲重定位复现步骤详见 **[docs/HW3_复现与上手指南.md](docs/HW3_复现与上手指南.md)** 第四节。

### 4.4 本地桌面 GUI 实时演示（Gazebo + RViz）
在本地 Linux 桌面终端开放 X11 权限后即可弹窗观看实时建图与重定位效果：
```bash
xhost +local:docker
# 若容器启动前尚未设置 DISPLAY，可执行 DISPLAY=$DISPLAY ./docker/run_container.sh 重新绑定
```

- **Demo 1：Gazebo + RViz 退化走廊实时建图**（将 `degen_enable:=false` 即可对比原版退化坍塌）
  ```bash
  # 终端 1
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && roslaunch hw3_sim sim_mapping.launch gui:=true rviz:=true degen_enable:=true"
  # 终端 2（自动巡航，也可改用 teleop_twist_keyboard 手动遥控）
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && rosrun hw3_sim auto_driver.py --route mapping"
  ```
- **Demo 2：Gazebo + RViz 未知位姿自动重定位**（需先完成 4.2 生成 `/workspace/maps/gazebo_corridor`）
  ```bash
  # 终端 1
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && roslaunch hw3_sim sim_relocalization.launch gui:=true rviz:=true x:=115.0 y:=17.0 yaw:=3.14159"
  # 终端 2
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && rosrun hw3_sim auto_driver.py --route reloc_zoneC"
  ```
- **Demo 3：开源数据集 `campus_small.bag` 先验地图重定位**（需先完成开源数据下载与建图导出）
  ```bash
  # 终端 1
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && roslaunch fast_lio_reloc reloc_campus.launch rviz:=true"
  # 终端 2（从第 150s 起播）
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && rosbag play /workspace/datasets/campus_small.bag -s 150 -r 1.0"
  ```

---

## 5. 详细文档与实验结果图表

- 📘 **详细技术文档**：[docs/HW3_项目详细说明文档.md](docs/HW3_项目详细说明文档.md)
- 🛠️ **完整本地复现与上手指南**：[docs/HW3_复现与上手指南.md](docs/HW3_复现与上手指南.md)

### 开源数据集 `campus_small` 盲启动重定位
![开源数据集重定位](results/figures/exp1_opensource_map_traj.png)

### Gazebo 105m 退化走廊对比 & 特征值激活曲线
![Gazebo退化轨迹对比](results/figures/exp2_gazebo_degeneracy_comparison.png)
![Hessian特征值曲线](results/figures/exp2_eigenvalues_corridor.png)
![3D建图对比](results/figures/exp2_3d_map_comparison.png)

### Gazebo 未知位姿先验地图自动重定位
![Gazebo重定位](results/figures/exp3_gazebo_relocalization.png)
