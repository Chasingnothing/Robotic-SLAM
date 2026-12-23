# HW3：激光雷达-惯导里程计算法研究 —— 本地复现与上手指南

本文档面向需要在自己机器上从零搭建环境并完整复现实验结果、录制演示或接入新数据的组员与开发者，所有命令均基于本仓库源码与 Docker 环境整理。

---

## 一、环境要求与前置准备

| 项目 | 建议配置 | 说明 |
| :--- | :--- | :--- |
| **操作系统** | Ubuntu 20.04 / 22.04 LTS（或支持 Docker + X11 的 Linux / WSL2） | 需支持运行标准 Linux Docker 容器 |
| **容器引擎** | Docker Engine (`>= 20.10`) | 用于一键隔离运行 ROS 1 Noetic + Gazebo + Livox-SDK |
| **GPU（可选）** | 支持 NVIDIA Container Toolkit 的显卡，**纯 CPU 亦可运行** | 仿真激光插件固定使用 CPU 射线模式（`gpu:=false`），无独显笔记本也能完整跑通所有实验；`run_container.sh` 会自动检测显卡并回退至 CPU 模式 |
| **磁盘空间** | 建议预留 **≥ 12 GB** | Docker 镜像约 6 GB，若同时下载两个开源数据集并录制 Gazebo bag 约需 3 GB |

---

## 二、从零构建 Docker 环境与编译

### 2.1 克隆仓库
```bash
git clone https://github.com/Chasingnothing/Robotic-SLAM.git
cd Robotic-SLAM
```

### 2.2 构建 Docker 镜像 `hw3_noetic:latest`
`docker/Dockerfile` 基于 `osrf/ros:noetic-desktop-full`，自动安装 Velodyne Gazebo 插件、Livox-SDK、`evo`、`gdown` 等全部依赖：
```bash
docker build -t hw3_noetic:latest -f docker/Dockerfile docker
```
> 若本地网络需要代理访问 GitHub / ROS apt 源 / PyPI，可追加宿主机网络与构建参数（按需替换为自己的代理地址）：
> ```bash
> docker build --network=host \
>   --build-arg HTTP_PROXY="http://127.0.0.1:<port>" \
>   --build-arg HTTPS_PROXY="http://127.0.0.1:<port>" \
>   -t hw3_noetic:latest -f docker/Dockerfile docker
> ```

### 2.3 启动持久化容器 `hw3_lio`
```bash
chmod +x docker/run_container.sh scripts/*.sh
./docker/run_container.sh
```
- 脚本会自动把当前仓库根目录挂载到容器内 **`/workspace`**，并透传当前终端已有的代理环境变量（若设置了 `HTTP_PROXY`/`HTTPS_PROXY`）与 `DISPLAY`。
- 进入容器交互终端：
  ```bash
  docker exec -it hw3_lio bash
  ```

### 2.4 编译 ROS 工作空间
```bash
docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && cd /workspace/catkin_ws && catkin_make -j\$(nproc)"
```
- 若修改了 `FAST_LIO`、`fast_lio_reloc` 或 `hw3_sim` 源码，只需重新执行上面这条 `catkin_make` 命令即可。
- 如需重新生成 Gazebo 105 m 走廊 `.world` 文件（默认仓库已自带生成好的 `degenerate_corridor.world`）：
  ```bash
  python3 scripts/gen_world.py
  ```

---

## 三、实验一复现：Gazebo 105 m 退化走廊仿真（无需下载外部数据）

本部分所有场景与传感器数据均由仓库自带的 `hw3_sim` 在本地实时仿真生成，不依赖任何外部数据集。

### 3.1 录制带真值的 Gazebo 退化走廊数据包
```bash
docker exec -it hw3_lio /workspace/scripts/record_gz_bag.sh
```
该脚本会自动完成以下工作（无头模式运行，耗时约 3.5 分钟）：
1. 启动 `roslaunch hw3_sim sim_world.launch gui:=false`；
2. 录制 `/velodyne_points`、`/imu/data`、`/ground_truth/odom`、`/clock` 到 `/workspace/datasets/gazebo_corridor.bag`；
3. 运行 `rosrun hw3_sim auto_driver.py --route mapping` 驱动小车从 Zone A 穿越 105 m 无特征走廊进入 Zone C；
4. 自动提取零点对齐的地面真值轨迹 `/workspace/results/gazebo_corridor/gt_zero.tum`。

### 3.2 运行 Baseline vs 改进版退化对比评测与先验地图导出
```bash
docker exec -it hw3_lio /workspace/scripts/run_gz_eval.sh
```
- 使用同一数据包 `gazebo_corridor.bag`（4× 速回放）依次运行：
  1. `baseline`（`degen_enable:=false`，原版 FAST-LIO2）
  2. `improved`（`degen_enable:=true, kf_save:=true`，纯 LIO 退化抑制改进版，同时导出先验地图到 `/workspace/maps/gazebo_corridor/`）
- 自动输出 `evo_ape` 与 1s `evo_rpe` 对比指标：
  - **Baseline 预期范围**：APE RMSE 约 `60~65 m`（走廊内发生倒滑坍塌）；
  - **Improved（纯 LIO）预期范围**：APE RMSE 约 `3.0~3.5 m`（↓~95%），1s RPE RMSE 约 `0.03 m`（↓~97%）。

### 3.3 运行两个未知出生点盲重定位评测
```bash
docker exec -it hw3_lio /workspace/scripts/run_gz_reloc_tests.sh
```
- 依赖上一步生成的 `/workspace/maps/gazebo_corridor/prior_map.pcd`，依次测试：
  1. **Spawn 1**（Zone C `(115.0, 17.0, yaw=180°)`，无初值冷启动并驶入退化走廊）；
  2. **Spawn 2**（Zone A `(4.0, -2.5, yaw=90°)`，无初值冷启动并巡航）。
- 自动打印重定位收敛日志与 `evo_ape`（无对齐 + SE(3) 对齐）误差结果（SE(3) RMSE 预期约 `0.03~0.08 m`）。

### 3.4 生成 Gazebo 实验对比图表
```bash
docker exec -it hw3_lio python3 /workspace/scripts/generate_report_plots.py
```
- 脚本会自动跳过尚未准备的开源数据集绘图，生成并更新 `/workspace/results/figures/` 下的 Gazebo 轨迹对比、Hessian 特征值曲线、3D 点云建图对比与重定位曲线图。

---

## 四、实验二复现：开源数据集验证（`quick_shack.bag` & `campus_small.bag`）

### 4.1 下载开源 rosbag 数据集
在容器 `hw3_lio` 内执行（已预装 `gdown`，若网络需代理请在宿主机开启容器前设置 `HTTP_PROXY`/`HTTPS_PROXY`）：
```bash
docker exec -it hw3_lio bash -c '
  mkdir -p /workspace/datasets/fastlio
  gdown --fuzzy "https://drive.google.com/file/d/1YqxHuDKzWUcda80QKBV61lXI86TXsGjP/view" -O /workspace/datasets/fastlio/quick_shack.bag
  gdown --fuzzy "https://drive.google.com/file/d/160zAWgFxbWGUAKMiI8tJcmSgSmBex5ZC/view" -O /workspace/datasets/campus_small.bag
'
```
- 若无法直连 Google Drive，也可从 FAST-LIO 官方仓库 / LIO-SAM 官方文档页面手动下载对应 `.bag` 后放入仓库本地的 `datasets/fastlio/quick_shack.bag` 与 `datasets/campus_small.bag`。

### 4.2 复现 `quick_shack.bag`（Livox Avia 基线验证）
在容器内分别开启两个终端（或后台运行 `roslaunch`）：
```bash
# 终端 1：启动 Livox Avia 建图
docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && roslaunch fast_lio mapping_avia.launch rviz:=false"

# 终端 2：播放数据包（完整 50s）
docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && rosbag play /workspace/datasets/fastlio/quick_shack.bag -r 1.0"
```
播放结束后对终端 1 按 `Ctrl+C`，会在 `catkin_ws/src/FAST_LIO/PCD/scans.pcd` 导出完整稠密点云地图。

### 4.3 复现 `campus_small.bag` 全程建图与先验地图导出
```bash
docker exec -it hw3_lio bash -c '
  source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash
  mkdir -p /workspace/maps/campus_small /workspace/results/campus_small
  roscore >/tmp/campus_roscore.log 2>&1 &
  sleep 2
  rosparam load $(rospack find fast_lio)/config/campus_vlp16.yaml
  rosparam set /keyframe_save/enable true
  rosparam set /keyframe_save/dir /workspace/maps/campus_small
  rosparam set /keyframe_save/dist_thresh 2.0
  rosparam set /keyframe_save/angle_thresh 0.26
  rosparam set /keyframe_save/map_voxel_size 0.20
  rosparam set /degeneracy/enable true
  roslaunch fast_lio mapping_campus.launch rviz:=false >/tmp/campus_map.log 2>&1 &
  MAP_PID=$!
  python3 /workspace/scripts/save_odom_tum.py /Odometry /workspace/results/campus_small/mapping_odom.tum &
  REC_PID=$!
  sleep 3
  rosbag play /workspace/datasets/campus_small.bag -r 2.0
  sleep 3
  kill -INT $MAP_PID $REC_PID 2>/dev/null || true
  wait $MAP_PID 2>/dev/null || true
  pkill -9 rosmaster rosout 2>/dev/null || true
'
```
完成后会在 `/workspace/maps/campus_small/` 下生成 `keyframes.txt`、`kf_*.pcd` 与 `prior_map.pcd`，并在 `/workspace/results/campus_small/mapping_odom.tum` 保存全校园参考轨迹。

### 4.4 复现 `campus_small.bag` 第 150 s 盲启动重定位
```bash
docker exec -it hw3_lio bash -c '
  source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash
  mkdir -p /workspace/results/campus_small
  roslaunch fast_lio_reloc reloc_campus.launch rviz:=false >/tmp/campus_reloc.log 2>&1 &
  RELOC_PID=$!
  python3 /workspace/scripts/save_odom_tum.py /localization/odometry /workspace/results/campus_small/reloc_s150_odom.tum &
  REC_PID=$!
  sleep 4
  rosbag play /workspace/datasets/campus_small.bag -s 150 -u 80 -r 1.0
  sleep 2
  kill -INT $REC_PID $RELOC_PID 2>/dev/null || true
  wait $RELOC_PID 2>/dev/null || true
  pkill -9 fastlio_mapping relocalization_node rosmaster rosout 2>/dev/null || true
  evo_ape tum /workspace/results/campus_small/mapping_odom.tum /workspace/results/campus_small/reloc_s150_odom.tum --no_warnings | grep -E "rmse|mean|median|max"
'
```
- 完成后再运行 `docker exec -it hw3_lio python3 /workspace/scripts/generate_report_plots.py` 即可生成全部 5 张实验图（含 `exp1_opensource_map_traj.png`）。

---

## 五、本地桌面可视化 GUI 演示（Gazebo + RViz）

在拥有本地桌面（X11）的 Linux 终端上开放容器 X11 访问权限：
```bash
xhost +local:docker
# 如开启容器时 DISPLAY 尚未设置，可重启容器以绑定当前桌面：
DISPLAY=$DISPLAY ./docker/run_container.sh
```

### Demo 1：Gazebo + RViz 105 m 退化走廊实时建图演示
- **终端 1**（启动 Gazebo 仿真 + 改进版 FAST-LIO2 + RViz）：
  ```bash
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && roslaunch hw3_sim sim_mapping.launch gui:=true rviz:=true degen_enable:=true"
  ```
  > 若需演示**原版 FAST-LIO2 在走廊坍塌倒滑的效果**，只需将 `degen_enable:=false` 再运行一次即可直观对比。
- **终端 2**（启动自动巡航脚本，也可改用 `rosrun teleop_twist_keyboard teleop_twist_keyboard.py` 手动键盘控制）：
  ```bash
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && rosrun hw3_sim auto_driver.py --route mapping"
  ```

### Demo 2：Gazebo + RViz 盲出生自动重定位演示
> 需先完成 3.2 节以生成 `/workspace/maps/gazebo_corridor/`。
- **终端 1**（将小车出生在 115 m 外的 Zone C 并旋转 180°）：
  ```bash
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && roslaunch hw3_sim sim_relocalization.launch gui:=true rviz:=true x:=115.0 y:=17.0 yaw:=3.14159"
  ```
- **终端 2**（驱动小车从 Zone C 驶回退化走廊，观察 `/localization/aligned_cloud` 自动对齐 `prior_map` 且走廊内保持跟踪）：
  ```bash
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && rosrun hw3_sim auto_driver.py --route reloc_zoneC"
  ```

### Demo 3：开源数据集 `campus_small.bag` RViz 先验地图重定位演示
> 需先完成 4.1 与 4.3 节以生成 `/workspace/maps/campus_small/`。
- **终端 1**：
  ```bash
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && source /workspace/catkin_ws/devel/setup.bash && roslaunch fast_lio_reloc reloc_campus.launch rviz:=true"
  ```
- **终端 2**（从第 150 秒半途起播，可现场演示自动匹配 `kf=88`，也可用 RViz 顶部的 **`2D Pose Estimate`** 按钮手动触发重新定位）：
  ```bash
  docker exec -it hw3_lio bash -c "source /opt/ros/noetic/setup.bash && rosbag play /workspace/datasets/campus_small.bag -s 150 -r 1.0"
  ```

---

## 六、关键参数速查表

| 所属模块 | 参数路径 | 开源数据集推荐值 (`reloc_campus.launch`) | Gazebo 走廊推荐值 (`sim_*.launch`) | 说明 |
| :--- | :--- | :---: | :---: | :--- |
| 预处理 | `preprocess/disable_fake_deskew` | `false` | `true` | Gazebo 瞬时激光扫描无时间戳，必须设为 `true` 禁用虚假偏航去畸变 |
| 退化检测 | `degeneracy/enable` | `true` | `true`（Baseline 为 `false`） | 退化检测与子空间抑制总开关 |
| 退化检测 | `degeneracy/trans_eig_low / high` | `5.0 / 25.0` | `30.0 / 55.0` | 平移 Hessian 最小特征值阈值 |
| 退化检测 | `degeneracy/trans_ratio_low / high` | `0.02 / 0.06` | `0.05 / 0.12` | 特征值条件比 $\lambda_{t1}/\lambda_{t3}$ 阈值 |
| 退化检测 | `degeneracy/use_wheel_odom` | `false` | `false`（可选开启） | 是否在严重退化时融合 `/wheel_odom` |
| 建图导出 | `keyframe_save/enable` | 建图时 `true` | 建图时 `true` | 导出 `kf_*.pcd`、`keyframes.txt` 与 `prior_map.pcd` |
| 重定位 | `local_crop_radius` / `scan_max_range` | `50.0 / 40.0` | `45.0 / 38.0` | **必须满足 `local_crop_radius > scan_max_range`** |
| 重定位 | `init_fitness_thresh` / `init_inlier_ratio` | `0.38 / 0.45` | `0.42 / 0.45` | 初始化成功判据：内点 RMSE 上限与内点比例下限 |
| 重定位 | `use_degeneracy_gate` | `true` | `true` | 退化时暂停局部地图 ICP 修正，防止拉偏全局位姿 |

---

## 七、常见问题排查与真机数据包扩展接入

1. **离线播包结束后 `scans.pcd` 或 `prior_map.pcd` 没有保存**：
   - **原因**：若设置了 `use_sim_time=true` 并配合 `rosbag play --clock`，播包结束后 `/clock` 停止推进，`laserMapping` 主循环里的 `rate.sleep()` 会阻塞，导致 `SIGINT` 后无法执行末尾写盘。
   - **解决**：离线回放 rosbag 建图时保持 `use_sim_time=false`（`mapping_sim_bag.launch` 与 `mapping_campus.launch` 已默认如此配置）。
2. **Gazebo 启动后无激光点云或 `fastlio_mapping` 报错丢点**：
   - 检查 `hw3_robot.urdf.xacro` 中 `VLP-16` 的 `gpu:=false`（CPU 射线插件在 Docker 环境中最稳定，切勿轻易改为 `gpu:=true`）。
   - 确认 `sim_vlp16.yaml` 中 `timestamp_unit: 0` 且 `disable_fake_deskew: true`。
3. **重定位一直卡在 `INITIALIZING` 且 `rmse` 巨大**：
   - 检查 `scan_max_range` 是否严格小于 `local_crop_radius`。若扫描点范围大于局部地图裁剪半径，外围点会拉高误差评分。
   - 检查 `map_dir` 下是否存在非空的 `keyframes.txt`、`kf_*.pcd` 与 `prior_map.pcd`。
4. **运行 GUI 时报 `cannot connect to X server` 或 RViz 黑屏**：
   - 确认在宿主机桌面执行过 `xhost +local:docker` 且重启过容器以同步 `DISPLAY`：`DISPLAY=$DISPLAY ./docker/run_container.sh`。
   - 若在无 NVIDIA 驱动的宿主机上启动 RViz/Gazebo 渲染异常，可尝试在运行命令前加 `LIBGL_ALWAYS_SOFTWARE=1`。
5. **强杀残留进程导致当前 Shell 退出**：
   - 清理残留 ROS / Gazebo 进程时请按精确进程名清理，避免 `pkill -f` 误杀当前执行命令：
     ```bash
     pkill -9 gzserver gzclient fastlio_mapping relocalization_node rosmaster rosout
     ```
6. **接入自定义 / 真机 rosbag 测试**：
   - 将真机 `.bag` 放入仓库 `datasets/`（对应容器内 `/workspace/datasets/`），用 `rosbag info` 查看 LiDAR/IMU 话题和 `PointCloud2` 字段；
   - 复制 `catkin_ws/src/FAST_LIO/config/campus_vlp16.yaml` 修改 `lid_topic`、`imu_topic`、`lidar_type`、`scan_line`、`timestamp_unit` 与外参 `extrinsic_T/R`（真实机械旋转/固态雷达务必保持 `disable_fake_deskew: false`）；
   - 先在建图时设置 `keyframe_save/enable: true` 导出先验地图，再用 `fast_lio_reloc` 验证重定位效果。
7. **（可选）开启 Gazebo 轮速退化融合压低 Z 轴残余漂移**：
   - 若希望在 Gazebo 105 m 走廊里将纯 LIO `3.16 m` 的 Z 轴残余漂移进一步压低至 `< 0.5 m`，可在 `hw3_robot.urdf.xacro` 将 `<publishOdom>` 设为 `true` 重录 `gazebo_corridor.bag`，并在 launch 中开启 `degeneracy/use_wheel_odom:=true`。
