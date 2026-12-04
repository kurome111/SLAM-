> 本页保留整理前的说明供研究代码参考。日常运行请先看项目根目录 README 和 run.sh。旧 output* 已迁入 results/legacy/ch13_outputs。

# Ch13 双目 SLAM 学习项目

Gazebo 仿真入口现在默认使用 **官方 VINS-Fusion：双目 + IMU + 官方回环**，
继续提供二维地图、完整 Nav2 和 RViz。原 ch13 方案可用 `./start_sim.sh --myslam`
作对照。源码版本、ROS 2 适配范围、配置和验证见 [VINS-Fusion 接入说明](vins_fusion.md)。

这个项目是在《视觉 SLAM 十四讲》第 13 章代码基础上整理出的双目 SLAM 学习版本：

```text
EuRoC 双目图像
        |
        v
光流前端（GFTT + LK） ---> 当前帧位姿估计 ---> 关键帧/地图点
        |                                      |
        |                                      v
        |                              g2o 局部 BA 后端
        v
ORB 描述子 + DBoW3 检索 + PnP/RANSAC 几何验证
                                               |
                                               v
                                     g2o 全局位姿图优化
                                               |
                                               v
                                  trajectory.txt / map.ply
```

## 1. 准备数据和依赖

当前配置使用 EuRoC `V1_01_easy`，目录应为：

```text
ch13/V1_01_easy/mav0/
  cam0/data/*.png
  cam1/data/*.png
  cam0/sensor.yaml
  cam1/sensor.yaml
```

`dataset.cpp` 会读取 EuRoC 的时间戳、图像和相机标定，并把右目图像按标定结果校正到左目坐标系。项目还需要 OpenCV、Eigen、Sophus、g2o、Pangolin、glog、gflags、CSparse 和 DBoW3；评估脚本需要 Python 3 和 NumPy。DBoW3 词典文件为：

```text
3rdparty/DBoW3/DBow3-master/orbvoc.dbow3
```

## 2. 编译

```bash
cd ch13
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
```

可执行文件位于 `ch13/bin/`：

```text
run_stereo_slam       # 推荐，名称与功能一致
run_kitti_stereo      # 历史名称，使用同一套实现
```

## 3. 运行完整序列

无图形界面的环境使用 headless 配置：

```bash
cd ch13
./bin/run_stereo_slam \
  --config_file=./config/euroc_headless.yaml
```

如果本机可以正常使用 Pangolin，也可以运行带 viewer 的配置：

```bash
./bin/run_stereo_slam \
  --config_file=./config/default.yaml
```

第一次启动会加载约 48 MB 的 ORB 词典，可能需要几十秒。`max_frames: -1` 表示处理完整序列；调试时可改成例如 `300`。

配置文件使用相对于 `ch13` 的路径，因此应先进入本目录再运行。常用工程命令已经整理到 `Makefile`：

```bash
make build       # 配置并编译
make test        # 编译并运行自动测试
make run         # 完整 SLAM + 稠密建图
make evaluate    # 评估已有轨迹
make ablation    # 三组公平消融
```

不修改 YAML 也可以直接覆盖常用参数：

```bash
./bin/run_stereo_slam \
  --config_file=./config/euroc_headless.yaml \
  --dataset_dir=./V1_01_easy/mav0 \
  --output_dir=./output_experiment \
  --max_frames=600 \
  --set=enable_dense_mapping=0,backend.run_global_ba=0
```

`--set` 接受逗号分隔的任意 `key=value`。配置中的 `random_seed: 0` 会固定 OpenCV/RANSAC 随机种子，减少重复实验中的随机差异；异步后端线程仍可能带来少量调度差异。

## 4. 输出结果

headless 配置默认输出到：

```text
ch13/output_headless/trajectory.txt
ch13/output_headless/keyframe_trajectory.txt
ch13/output_headless/tracking.csv
ch13/output_headless/statistics.txt
ch13/output_headless/metrics.json
ch13/output_headless/report/index.html
ch13/output_headless/map.ply
ch13/output_headless/dense_mesh.ply
ch13/output_headless/dense_mesh.ply.stats.txt
```

其中：

- `trajectory.txt` 是全帧 TUM 格式轨迹；只导出有跟踪位姿的帧。
- `keyframe_trajectory.txt` 是关键帧轨迹，用于单独检查后端优化。
- `tracking.csv` 逐输入帧记录状态，`statistics.txt` 汇总覆盖率、状态帧数、重定位、回环和前端耗时。
- `metrics.json` 保存 ATE/RPE 数值，`report/index.html` 汇总指标和轨迹、ATE、RPE 曲线，可直接用浏览器打开。
- `map.ply` 是 ASCII 格式的稀疏三维地图点，可以用 MeshLab 或 CloudCompare 打开。
- `dense_mesh.ply` 是 TSDF 零水平集提取的三角网格。
- `dense_mesh.ply.stats.txt` 记录融合关键帧、体素、三角面及视差过滤计数。

查看文件：

```bash
meshlab output_headless/dense_mesh.ply
```

没有 MeshLab 时，也可以安装 CloudCompare，或者在 Python 中用 Open3D 读取 PLY。这里使用 PLY 是为了避免之前 `pcl_viewer` 遇到的 `libusb_set_option` 动态库冲突。

## 5. 各模块职责

- `dataset.cpp`：读取 EuRoC 双目图像和标定。
- `frontend.cpp`：网格均匀 GFTT 角点、带光流误差/边界/前后向一致性检查的 LK 光流、双目三角化、当前帧位姿估计、运动约束关键帧插入。
- `backend.cpp`：局部 BA；检测回环后建立关键帧位姿图并做全局优化。
- `loop_closing.cpp`：只对关键帧提取 ORB；DBoW3 做候选检索；双向比率交叉匹配后用严格内点比例和重投影误差的 PnP/RANSAC 验证。
- `dense_mapper.cpp`：在最终关键帧位姿上运行 StereoSGBM 和左右一致性过滤；默认稀疏 TSDF 融合并用 marching tetrahedra 导出三角网格，也保留点云模式作对照。
- `map.cpp`、`mappoint.cpp`：维护关键帧、地图点及观测关系。
- `visual_odometry.cpp`：总控数据流，并在退出时保存轨迹和地图。
- `viewer.cpp`：Pangolin 可视化，headless 模式可关闭。

前端和地图的鲁棒性策略：

1. LK 前后向跟踪同时检查 OpenCV 光度误差、回程误差和图像边界；双目匹配增加极线误差、视差和深度门限。
2. GFTT 先提取候选角点，再按 `3 x 4` 网格分配特征预算，避免特征集中在单一区域。
3. ORB 重定位/回环只保留相互最佳的比率匹配，PnP 要求 `min_inliers` 且内点比例不低于 `loop.min_inlier_ratio`。
4. 重定位先生成候选位姿，下一帧必须恢复到 `TRACKING_GOOD` 才确认，否则丢弃候选。
5. 地图点清理无效坐标、显式外点和长期单关键帧弱支持点；离开活跃窗口但仍有效的点保留在全局地图中。
6. 关键帧插入同时考虑最小帧间隔、跟踪内点数和相对平移/旋转，减少重复关键帧。

前端仍然是光流，ORB 只用于回环检索和几何验证；因此这不是把前端改成 ORB-SLAM，而是“光流跟踪 + ORB 回环”的混合结构。

## 6. 稠密建图

稠密建图在 SLAM 完整运行、后端停止后执行，不参与实时跟踪。程序读取抽样关键帧的校正双目图像，用 `StereoSGBM` 计算像素视差，并沿相机射线在截断带内融合有符号距离：

```text
disparity -> left/right check -> depth -> optimized T_wc -> sparse TSDF -> zero-crossing mesh
```

默认配置会生成：

```text
ch13/output_headless/dense_mesh.ply
```

这是带灰度顶点颜色和三角面的 PLY，EuRoC 相机本身是灰度相机，因此没有真实颜色。查看方法：

```bash
meshlab output_headless/dense_mesh.ply
```

主要参数位于 `config/euroc_headless.yaml`：

- `dense.mode: tsdf`：默认 TSDF 网格；设置为 `pointcloud` 可导出旧式体素点云。
- `dense.pixel_stride`：像素采样间隔，减小会更密但更慢。
- `dense.keyframe_stride`：稠密融合的关键帧抽样间隔。
- `dense.num_disparities`：视差搜索范围，必须是 16 的倍数。
- `dense.min_depth`、`dense.max_depth`：深度过滤范围。
- `dense.voxel_size`：TSDF 体素大小；减小会提高网格分辨率并增加内存/耗时。
- `dense.tsdf_truncation`：表面前后的 TSDF 截断带宽度。
- `dense.tsdf_min_weight`：提取网格时要求的最小融合权重。
- `dense.mesh_min_component_triangles`：删除三角面数量低于该值的孤立小组件。
- `dense.max_points`：TSDF 哈希体素数量上限。
- `dense.lr_consistency`：左右视差一致性阈值，单位为像素；不一致的匹配会被丢弃。
- `dense.uniqueness_ratio`、`dense.speckle_window_size`、`dense.speckle_range`：StereoSGBM 的匹配唯一性和散斑过滤参数。

左右一致性会额外计算右到左视差，TSDF 则在多个关键帧间累积表面距离与灰度，较单点体素平均更能压制孤立深度噪声并输出连续三角面。导出阶段会复用共享顶点、删除退化面和孤立小组件，并写入顶点法线；MeshLab 中应使用 `dense_mesh.ply` 而不是旧的 `dense_map.ply`。它不会替代位姿优化：相机轨迹漂移仍会直接造成网格变厚、重影或破碎。

稠密地图依赖最终优化后的相机位姿；如果位姿仍有漂移，墙面会出现重影，这是正常的稠密融合误差表现。

## 7. 重定位、地图点融合和精度评估

前端跟踪状态进入 `LOST` 时，会先用当前图像的 ORB 描述子查询关键帧数据库，再以候选关键帧的三维点和当前图像二维特征运行 PnP/RANSAC。达到 `loop.min_inliers` 后恢复相机位姿，并把通过验证的特征关联到地图点。地图已经存在但重定位失败时不会再次 `StereoInit`，而是保持 `LOST`，等待后续帧继续重定位，避免把多个局部坐标系混进同一张地图。

双向 LK 检查会过滤前后向回程误差超过 1 像素的跟踪点；双目匹配还会过滤极线误差、负视差和异常深度。已有地图点的右目观测会被加入局部 BA。局部 BA 固定当前活跃窗口中最老的关键帧，消除 6DoF gauge freedom。

回环匹配中的几何内点会产生地图点融合候选。全局位姿图优化后，代码将地图点变换到优化后的坐标系，只融合距离小于 0.15 m 的点，并把源点的观测关系转移到保留点。

完整运行结束后计算 EuRoC ATE/RPE：

```bash
cd ch13
python3 tools/evaluate_euroc.py \
  --trajectory output_headless/trajectory.txt \
  --dataset V1_01_easy/mav0 \
  --aligned-output output_headless/trajectory_aligned.txt \
  --json-output output_headless/metrics.json \
  --report-dir output_headless/report
```

脚本使用 `cam0/sensor.yaml` 中的 `T_BS` 将机体真值转换为 cam0 真值，按时间戳最近邻关联（默认最大时间差 20 ms），再对估计轨迹做 SE(3) 刚体对齐。ATE 为位置误差；RPE 默认比较相隔 1 秒的相对平移和旋转误差。报告目录会生成轨迹、ATE、RPE 的 SVG 曲线，不依赖 Matplotlib，只需要 Python 3 和 NumPy。

在同一条序列上运行公平的回环/全局 BA 消融：

```bash
python3 tools/run_ablation.py \
  --dataset V1_01_easy/mav0 \
  --output-root output_ablation_fair
```

脚本依次测试 `relocalization_only`、`pose_graph` 和 `full`，三组都保留相同的 ORB 重定位能力，只改变是否加入回环约束和全局 BA；稠密建图会自动关闭以节省时间。最终输出 `output_ablation_fair/README.md`、`summary.csv`、`index.html`，每个实验目录还包含 JSON 指标和 HTML/SVG 报告。调试脚本本身时可先使用 `--max-frames 600`。已有结果只需重建汇总时可增加 `--summarize-only`。

2026-11-02 的完整 `V1_01_easy` 公平消融均处理 2912 帧，输出 2345 个有效位姿，轨迹覆盖率为 `80.5%`。`relocalization_only` 的 ATE/RPE 平移/RPE 旋转 RMSE 为 `0.619 m / 0.0889 m / 1.930 deg`；加入一次回环位姿图后为 `0.659 m / 0.0888 m / 1.939 deg`；再运行全局 BA 后为 `0.609 m / 0.1160 m / 2.498 deg`。这说明当前全局 BA 只略微改善了全局 ATE，却恶化了局部相对运动误差，回环约束和全局 BA 仍需要继续改进。报告精度时必须同时写明覆盖率，不能把 LOST 帧排除后只展示 ATE。

## 8. 当前版本的边界

当前版本已经可以从 EuRoC 完整序列生成稀疏地图、TSDF 网格、重定位、回环优化和量化报告，但它仍是教学版，主要限制是：

1. 当前只在 `V1_01_easy` 做了完整回归；跨序列泛化要等其他数据下载完成后再验证。
2. 有效轨迹覆盖率为 `80.5%`，长时间 LOST 仍是最明显的前端鲁棒性问题。
3. 当前只有一个被接受的回环；公平消融显示位姿图和全局 BA 尚未稳定改善全部指标。
4. 地图点融合只使用通过几何验证的匹配，尚未加入更严格的共视图、地图点描述子和重复观测一致性检验。
5. TSDF 使用灰度双目深度，没有动态物体剔除、语义信息、GPU 加速和在线增量网格更新。
6. ROS2 已接入双目相机、TF、机器人模型、占据栅格与 Nav2；完整运动路线的跟踪质量与导航效果仍需在仿真中验证。

局部 BA 会固定当前活跃窗口中最老的关键帧，以消除 BA 的 6DoF gauge 自由度。固定已经被滑动窗口移除的历史关键帧是无效的，因为它通常不再连接当前活跃地图点。

后续可以增加更多序列的回归测试、更严格的融合验证，以及基于 ATE/RPE 的关键帧和跟踪参数调优。

## 9. ROS2 在线接口和 RViz2 演示

这一层把原算法改成可复用的在线双目 SLAM 节点，而不是在 ROS2 中另写一套算法。节点使用 ApproximateTime 同步左右图像，从 `CameraInfo` 获取校正后的内参和基线，并调用与离线程序相同的前端、后端、重定位和回环模块。

先编译并加载 ROS2 包：

```bash
cd ch13
source /opt/ros/humble/setup.bash
colcon --log-base ros2_log build \
  --base-paths . \
  --build-base ros2_build \
  --install-base ros2_install \
  --packages-select myslam \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source ros2_install/setup.bash
```

用已有 EuRoC 数据直接启动 SLAM 和 RViz2：

```bash
export ROS_LOG_DIR=$PWD/ros2_runtime_logs
ros2 launch myslam euroc_demo.launch.py \
  dataset_dir:=$PWD/V1_01_easy/mav0 \
  playback_rate:=1.0 \
  use_rviz:=true
```

也可以使用 `make ros-demo`。第一次收到图像时要加载约 48 MB 的 ORB 词典，虚拟机中可能等待约 30 秒；EuRoC 发布器会在第一帧后等待 SLAM 状态握手，不会在加载期间跳过一大段数据。无桌面环境可设置 `use_rviz:=false`，短测试可增加 `max_frames:=200`。

在线 SLAM 的接口为：

| 类型 | 名称 | 内容 |
|---|---|---|
| 订阅 | `/stereo/left/image_rect` | 校正后的左目灰度图 |
| 订阅 | `/stereo/right/image_rect` | 校正后的右目灰度图 |
| 订阅 | `/stereo/left/camera_info` | 左目内参与投影矩阵 |
| 订阅 | `/stereo/right/camera_info` | 右目投影矩阵，`P[3] / P[0]` 给出基线 |
| 发布 | `/visual_slam/odometry` | SLAM 相机位姿 |
| 发布 | `/visual_slam/path` | 完整估计轨迹 |
| 发布 | `/visual_slam/map_points` | 稀疏三维地图点 |
| 发布 | `/visual_slam/status` | 前端状态枚举 |

EuRoC 没有机器人轮速里程计，因此演示 launch 使用 `align_to_odom=false`，发布 `map -> stereo_left_optical_frame`。接 Gazebo 机器人时使用默认 `align_to_odom=true`：机器人底盘或 EKF 提供连续的 `odom -> base_link -> camera`，SLAM 只发布经过全局矫正的 `map -> odom`。这样回环不会让局部控制坐标系突然跳变。

只连接真实相机或 Gazebo 双目话题时运行：

```bash
ros2 launch myslam stereo_slam_rviz.launch.py \
  left_image_topic:=/camera/left/image_rect \
  right_image_topic:=/camera/right/image_rect \
  left_camera_info_topic:=/camera/left/camera_info \
  right_camera_info_topic:=/camera/right/camera_info \
  camera_frame:=camera_left_optical_frame \
  align_to_odom:=true \
  use_sim_time:=true
```

EuRoC 播放完成后会通知 SLAM 显式停止后端并保存结果，不再依赖手动 `Ctrl-C` 才保存。结果写入绝对路径 `output_dir`，包括 `trajectory.txt`、`keyframe_trajectory.txt`、`tracking.csv`、`statistics.txt` 和 `map.ply`。保存后 RViz 保持打开，便于继续检查地图和轨迹；查看完再关闭窗口或按 `Ctrl-C`。ROS2 安装包同时携带 ORB 词典、DBoW3 和本项目使用的 Pangolin 共享库。

## 10. Gazebo Harmonic 与 Nav2 仿真导航

### 全功能一键启动（包含 Nav2，推荐）

在虚拟机桌面终端执行，无需手动 `source`：

```bash
cd ch13
./start_sim.sh
```

默认启动 Gazebo Harmonic、机器人、ROS/Gazebo 桥接、官方双目惯性 VINS-Fusion 与回环、二维占据建图、
Nav2 和 RViz2，并自动打开“键盘控制”和“建图诊断”两个终端。第一次未编译时自动编译；
已有安装时直接启动。修改源码、配置或场景后使用 `./start_sim.sh --build` 更新安装。
运行前请先在旧启动终端按 Ctrl+C 停止上一次仿真，避免重复节点和机器人。

需要全部仿真导航功能时，使用 `./start_sim.sh` 或 `./start_sim.sh --build`，
不要加 `--mapping`；该选项会明确关闭 Nav2。终端启动提示应为
`Nav2=true，RViz=true`。等待视觉跟踪、地图与定位有效后，可在 RViz 点击
`Nav2 Goal` 下发导航目标；`Localization inactive` 不能替代视觉 SLAM 状态，
本启动使用视觉 SLAM 提供 `map -> odom`，没有启动 AMCL。

常用选项：

```bash
./start_sim.sh --build           # 更新并启动全部功能，包含 Nav2
./start_sim.sh --mapping         # 只建图，暂不启动 Nav2
./start_sim.sh --check           # 仅检查环境和 launch 参数
./start_sim.sh --no-rviz         # 关闭 RViz，保留 Gazebo 窗口
./start_sim.sh --no-tools        # 不自动打开控制和状态终端
```

等待 ORB 词典加载完成、状态终端显示 `status=1 (GOOD)` 后，在自动打开的键盘终端
进行低速探索：

```bash
~/slambook2-master/ch13/start_sim.sh --teleop
```

初始线速度为 0.1 m/s、角速度为 0.2 rad/s，按 `k` 停止。导航时停止键盘控制，
待地图与定位有效后再用 RViz 的 Nav2 Goal 下发目标。主启动终端按 Ctrl+C 停止整套
launch；键盘终端单独按 Ctrl+C 退出。

默认 RViz 导航界面会打开以下显示项，无需自行 Add：

| 显示项 | 内容 |
| --- | --- |
| Global Costmap / Local Costmap | 全局、局部彩色代价地图（半透明叠加） |
| Global Navigation Plan | 绿色全局规划路径，话题 `/plan` |
| Local Navigation Plan | 橙色局部控制路径，话题 `/local_plan` |
| Robot Footprint | 黄色机器人碰撞轮廓 |
| Optimized SLAM Path | 蓝色已行驶的视觉轨迹 |
| Navigation 2 面板 | 导航状态、反馈、剩余距离与取消等操作 |

全局和局部规划路径只在接受导航目标、开始规划或控制后产生，键盘驾驶不会自动
生成导航路径。先最小化遮住 RViz 的键盘终端，在已知可通行区域点击 `Nav2 Goal`，
按住左键拖动设定目标朝向再松开；导航时不要同时按键盘发速度指令。
左侧 `Views` 默认折叠，给导航状态面板留出空间。修改后的界面配置需要重新加载；
已有仿真可只关闭 RViz 窗口，再在已 source 工作空间的终端运行：

```bash
ros2 run rviz2 rviz2 -d "$(ros2 pkg prefix myslam)/share/myslam/rviz/mapping_nav2.rviz" --ros-args -p use_sim_time:=true
```

也可以手动启动两个功能：`./start_sim.sh --teleop` 运行键盘控制，
`./start_sim.sh --status` 持续显示 `/visual_slam/status`（0=初始化、1=良好、
2=较弱、3=丢失）。如果桌面没有可用终端模拟器，使用 `--no-tools` 后手动执行这两个命令。

每次运行的独立目录打印在终端，位于 `ch13/ros2_runtime_logs/sim-时间-随机后缀/`：
`console.log` 保存运行输出，`ros/` 保存 ROS 日志，`output/` 是 SLAM 结果目录。
二维 `/map` 仍需通过地图保存工具另行保存，不会因这个脚本自动导出为导航地图。
环境检查不等于在线跟踪或导航验证；脚本复用现有算法，不改变跟踪质量。

你的方案是合理的，但要把三个不同层次分开：Gazebo 提供机器人运动、双目相机和轮速里程计；本项目提供视觉定位与全局矫正；Nav2 消费二维占据地图、TF、里程计和传感器障碍数据。RViz2 只负责显示和下发目标，并不负责建图或运动控制。

当前 `/visual_slam/map_points` 是视觉稀疏路标，`dense_mesh.ply` 是离线三维重建，它们都不能直接作为 Nav2 的 `nav_msgs/OccupancyGrid`。为此项目新增了独立的 `stereo_occupancy_mapper`：它用 StereoSGBM 生成深度，按高度过滤障碍，并在 `map` 坐标系中用射线更新自由空间和障碍端点，同时发布：

| 话题 | 类型 | 用途 |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | Nav2 全局静态层使用的二维地图 |
| `/stereo/depth/points` | `sensor_msgs/PointCloud2` | Nav2 局部体素层的障碍标记输入 |
| `/stereo/depth/filtered_points` | `sensor_msgs/PointCloud2` | 包含地面的可靠深度，仅用于局部体素清障 |

`config/nav2_stereo.yaml` 保存本机器人对 Humble Nav2 示例参数的覆盖，启动时递归
合并，保留控制器、规划器等默认配置。局部体素高度覆盖 1.6 米，避免原先 0.8 米
上限丢掉高处障碍。全局、局部地图使用覆盖车体、车轮和相机的矩形 footprint，
DWB 使用 `ObstacleFootprint` 检查完整轮廓。标记与清障使用独立来源，清障点包含
地面但不标记地面；全局只消费可随回环重建的 `/map`。`--mapping` 不再需要安装
Nav2 软件包。这些配置不替代实际路线上的避障验证。

### 近距离伪障碍与深度诊断

仿真二维建图的参数在 `launch/gazebo_nav2.launch.py` 的 `occupancy_mapper`
节点中，不在 `default.yaml` 或 `ros2_stereo.yaml`。当前最大深度为 4 米；假定
视差误差为 0.5 像素，用 `0.5 * Z² / (fx * baseline)` 作为深度敏感度筛选量，
超过 `max_depth_uncertainty=0.20` 米的点会被剔除。这不是标定过的误差概率。
因此实际可用距离可能小于 4 米，当前相机约为 3.3 米。相机画面的远裁剪仍为
20 米；能看见的远处物体不一定适合累积进导航地图。最小深度仍为 0.3 米，
靠得更近无法通过这些过滤恢复深度，应控制机器人保留距离。

SGBM 增加显式反向视差匹配（误差不超过 `lr_tolerance=1.0` 像素）与 3x3
邻域检查，拒绝孤立点和不连续边缘。覆盖范围会减少，细小物体边缘也可能丢失，
不应仅以地图看起来干净来评价避障安全性。

点云和栅格复用同一地面拟合算法（`filter_ground=true`）：仅以 z=0 附近 15 厘米
内的点作为候选，要求至少 30 个内点、50% 支持率、二维空间覆盖、法向偏离竖直
不超过 10 度、平面在原点的偏移不超过 8 厘米。证据不足时回退 z=0 高度判定；
拟合成功后，障碍高度相对于局部地面计算，保留原 8 厘米障碍门限。实时点云在
odom 坐标系判定，历史栅格在优化后的 map 位姿下重新判定。适用于当前平地场景，
不处理任意坡道、台阶或严重姿态漂移。

诊断话题（均在相机坐标系中，Best Effort，RViz 的 Decay Time 设为 0）：

| 话题 | 内容 |
|---|---|
| `/stereo/depth/raw_points` | 深度范围内的抽样 SGBM 点，尚未额外做一致性和高度筛选 |
| `/stereo/depth/filtered_points` | 通过视差一致性、邻域与深度敏感度筛选的点，包含地面 |
| `/stereo/depth/ground_points` | 高度在 -5 厘米至 8 厘米之间的近地面点（含门限以下物体） |
| `/stereo/depth/points` | 最终障碍点，供导航使用 |

对照时取消勾选 Map、Global/Local Costmap，以免历史栅格遮挡当前帧。
日志 `Depth filter` 报告各阶段点数与 `plane_fitted`，后者为 0 不表示已拟合出
地面。诊断点云仅在有订阅者时序列化发送。原来已累计的伪障碍需重新运行建图，
单独刷新 RViz 不会清除旧观测。修改参数后用 `./start_sim.sh --build --mapping`。

### 诊断“优化执行了但地图仍然偏”

启动前在旧主终端按 Ctrl+C 停止仿真，然后运行：

```bash
./start_sim.sh --build --mapping
```

现在会自动打开“键盘控制”和“建图诊断”终端；诊断中包含跟踪状态，无需额外
打开原来的状态终端。也可另开终端执行 `./start_sim.sh --diagnose`。
它只读日志和 ROS 话题，不控制机器人，也不清空地图。
自动打开的终端固定绑定本次日志目录；单独运行 `--diagnose` 则在启动时选择
最近一次运行目录，切换仿真后需要重新打开该终端。

诊断内容包括：

- 全局优化前后的加权目标值、关键帧最大平移/旋转改变量、优化耗时。
- 回环约束的平移/旋转残差 RMSE：优化前、位姿图后、全局 BA 后/最终三个阶段。
  这些是内部约束残差，不是真值 ATE/RPE；目标值降低不等于地图一定正确。
- 全局 BA 是否执行，或是否因 `backend.global_ba_max_keyframes` 上限而跳过。
- 地图重构原因：`new_scan`（新增观测）、`pose_correction`（历史位姿校正）、
  两者同时发生，或 `unchanged`。记录新增/校正观测数、最大位姿改动、变化栅格数
  以及从占据变为非占据的栅格数。栅格计数不是墙体准确率。
- 候选深度、接受深度、各类剔除数量、图像时刻 TF 是否存在、轨迹话题是否停更。

相关话题可用 ROS 命令单独查看：

```bash
ros2 topic echo /mapping/diagnostics
ros2 topic echo /stereo/depth/diagnostics
```

每次运行会保存 `ros2_runtime_logs/sim-*/output/optimization.csv`（每次全局优化
一行）和 `optimization_poses.csv`（每个关键帧优化前、位姿图后、最终三个阶段的
相机到 SLAM 世界坐标系位姿，`x y z qx qy qz qw`）。后者是 SLAM 内部坐标系，
不能直接当成 Gazebo 真值或 ROS `map` 位姿。文件在事件完成后刷新，不必等退出。
尚未发生回环时不会生成这两个文件。
诊断终端还把最近状态写入本次目录的 `diagnostics/report.json`，并持续刷新。

停止仿真后也可回看指定日志，无需 ROS、NumPy 或 OpenCV Python：

```bash
python3 scripts/diagnose_mapping.py --run-dir ros2_runtime_logs/你的运行目录
```

旧日志只能报告原来已有的数据；想看到新增的位姿和栅格改变量，需要重启使用新程序。
诊断提示用于定位问题，不能自动证明某次回环正确或已经消除墙体重影。

### 墙体重影与导航图层

默认 RViz 使用项目内 `rviz/mapping_nav2.rviz`：显示 `/map`、机器人、优化轨迹、
全局/局部规划路径与代价地图。排查建图重影时，暂时取消勾选 Global Costmap 和
Local Costmap，单独观察占据地图。
粉色、青色和紫色区域是导航代价，评估墙体位置时先只看 `/map` 的黑色占据格。

全局导航使用重建后的 `/map` 静态层与膨胀层，不再额外累计全局障碍层的旧点。
实时深度障碍仍进入 `odom` 坐标系下的滚动局部代价地图，用于近距离避障。
这避免旧全局障碍在回环修正后残留；不会修正错误的原始深度或错误回环。

原 ch13 后端（`--myslam`）的在线 `ros2_stereo.yaml` 默认关闭耗时的全量全局 BA，保留局部 BA、回环检测、
全局位姿图优化和历史地图重建。2026-11-13 长时间运行的前 8 次全局 BA 均耗时
后被回环保护拒绝，最慢约 15 秒，并伴随最长 3.3 秒的图像时间间隔；没有必要
仅为了让全局 BA 执行而提高 400 关键帧上限。离线配置仍可启用该功能做对照。

全局 BA 启用时包含已验证的回环相对位姿约束。若候选解使任意回环的平移
残差比位姿图结果增大超过 2 厘米，或旋转残差增大超过 0.5 度，则不写回此次
BA 的位姿、地图点及外点判定，保留位姿图结果；诊断显示 `ba=rejected_loop_regression`。
这些是内部一致性的保护阈值，不是真值精度保证。错误回环仍需独立验证。

修改后停止旧主终端，再用 `./start_sim.sh --build` 编译并重新建图，保留全部
Nav2 功能；先用低速键盘探索，地图稳定后再下发导航目标。不能通过重启 RViz
修复旧建图数据。

### 启动后怎样合理建图

长期漂移的实测判读、IMU 接入顺序、四个定位实验和路线规划，见
[从基础 SLAM 到可诊断的建图项目](mapping_workflow.md)。

1. 在旧主终端按 Ctrl+C 正常结束，再运行 `./start_sim.sh --build`。不要在运行
   中重置 Gazebo 时间，或同时开两套 launch。先让机器人静止，等待词典加载
   完成、`status=1 (GOOD)`、`/map` 出现，并确认状态连续稳定后再移动。
   默认出生朝向为 0.5 弧度，面向近处纹理箱体，避免近物都落在双目匹配的边缘盲区。
   自定义初始朝向可用 `ros2 launch myslam gazebo_nav2.launch.py spawn_yaw:=0.5`。
   `spawn_yaw` 相对于 Gazebo 的 world；轮速 odom 将出生时车头方向作为零航向。
   Gazebo launch 同时把该值传给 SLAM 的 `initial_map_yaw`，使 map 初始方向
   与 Gazebo world 一致：默认 RViz 中机器人的初始偏航也为 0.5 弧度。
   此对齐统一应用于机器人 TF 与 ROS 发布的视觉里程计、历史轨迹和地图点，
   地图随轨迹重建。
   RViz 的观察角度与 Gazebo 透视视角可以不同，判断方向应以坐标轴和 TF 为准。
   RViz 新增 `Robot Axes (red X forward)`，红色 X 轴标识车头，绿色 Y 轴标识左侧。
   若已 GOOD 但地图仍为空，检查深度诊断；有效深度为零时，应缓慢转向约 1–3 米
   内有纹理的物体，再确认 `/map`，不应无限静止等待或直接下发导航目标。
2. 首轮使用线速度约 0.08–0.10 m/s、角速度约 0.15–0.20 rad/s。当前键盘初值
   是 0.10 和 0.20；不要反复用 q/w/e 提速。此前截图中的 0.61 m/s 已高于
   本轮建议，尤其在虚拟机低帧率、转弯或回环优化时更容易跨过较大图像运动。
   这些数值是当前场景的起始建议，不是经过路线验证的最优参数。
3. 先选一个有纹理的障碍物绕小圈，从相近视角回到已看过的位置；稳定后再沿房间
   外围扩展，最后补中间区域。与墙和障碍保留约 1 米距离，保持相邻视野重叠。
   拐弯慢转，避免高速原地旋转、连续倒车和在纹理稀少的地面方向久转。
4. 每完成一个小回路，停几秒观察跟踪和历史地图重建。GOOD 仅表示当前匹配通过
   门限，不保证位姿准确。持续 WEAK 或进入 LOST 时先按 k 停车；确认重新定位
   并恢复稳定后再走，不要靠加速或乱转强行续建。
5. 评价墙是否歪时，暂时关闭 Global Costmap、Local Costmap 和蓝色历史轨迹，
   单独看 `/map` 的黑色格子。彩色区域是导航代价膨胀，蓝线是历史运动轨迹。
   如果同一墙从不同方向观察后仍明显分叉，应停止扩图，保留日志排查。
6. 完成覆盖后，从与初次观察相近的方向回到起点附近，停止数秒，检查回环/重建
   记录和墙体一致性。地图稳定后先保存二维导航地图，再按 Ctrl+C 保存 SLAM
   轨迹和稀疏点云。Nav2 可以保持运行；下发目标时停止键盘速度控制。

在仿真仍运行、`/map` 有效时，另开终端保存二维地图：

```bash
cd ch13
source /opt/ros/humble/setup.bash
source ros2_install/setup.bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f maps/stereo_lab \
  --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0
```

该命令保存 `maps/stereo_lab.yaml` 与地图图像；不保存可继续优化的视觉 SLAM
状态，也不会在下次启动时自动恢复本项目的视觉地图。
参见 [Nav2 官方建图与保存说明](https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/)。

### 使用已保存的地图导航

退出原来的在线建图和独立地图预览，再在仿真桌面运行：

```bash
cd ch13
./start_sim.sh --map maps/stereo_lab_20261118_181004.yaml
```

将路径换成要加载的地图 YAML，PGM 保持在 YAML 指定的位置。该模式启动 Gazebo、
地图服务器和 Nav2。车载双目相机持续计算深度，障碍深度投影为
`/stereo/depth/localization_scan`，供 AMCL 与旧二维地图匹配，车轮里程计用于预测。
该话题使用 ROS 的 `LaserScan` 消息格式，数据来自双目图像。相机视野外或深度无效的
方向保持无测量。Nav2 同时用双目点云更新局部代价地图，保存的底图继续用于全局规划。
AMCL 以仿真出生位姿作为初始估计。若 RViz 中机器人位置和朝向明显不符，可用
**2D Pose Estimate** 在旧图上给出实际起点和朝向，等定位稳定后用 **Nav2 Goal**
下发目标。视野多为白墙或障碍太远时，有效深度可能不足，先让相机看向近处有纹理的
固定障碍。继续建新图时运行 `./start_sim.sh`，使用原有视觉 SLAM。

### 轮速融合与平地约束

这一节描述原 ch13 后端，使用 `./start_sim.sh --myslam` 或 `slam_backend:=myslam`
启用。仿真入口现在默认采用官方 VINS-Fusion 双目 + IMU；其参数与验证见
[VINS-Fusion 接入说明](vins_fusion.md)。原后端启用轮速融合和平地运动约束，并保留完整 Nav2。
轮速参与每帧位姿预测、视觉跟踪优化、关键帧局部 BA 和回环后的全局位姿图；
高度及倾斜约束相对首个关键帧建立，允许水平方向移动和偏航回环校正。
这是优化内部的约束，不只是将 RViz 显示的轨迹压平。

节点从图像时间戳对应的 `odom -> stereo_left_optical_frame` TF 获取轮速位姿。
若该时刻 TF 不可用，等待后续双目图像，不能回退到任意最新 TF 或静默切回纯视觉。
平地模式还拒绝相对轮速高度差超过 0.10 米或倾斜差超过 0.10 弧度的跟踪、
重定位及回环候选，防止明显不合理的位姿继续进入地图；此时应停车检查日志。

融合权重在 `config/ros2_stereo.yaml` 的 `odometry.*` 中设置：

| 参数 | 当前值 | 意义 |
| --- | --- | --- |
| `translation_sigma` | 0.05 m | 相对轮速平移约束尺度 |
| `rotation_sigma` | 0.05 rad | 相对轮速旋转约束尺度 |
| `height_sigma` | 0.01 m | 平地高度约束尺度 |
| `tilt_sigma` | 0.01 rad | 平地倾斜约束尺度 |

尺度越小约束越强。这些是当前模型的名义权重，没有做真实噪声标定，也没有融合 IMU。
轮速打滑仍会影响水平定位；平地模式只适用于当前平坦场景，不能用于坡道、台阶或
真实车身倾倒。差速里程计的零俯仰不代表 Gazebo 车身实际没有倾斜，需要模型真值核对。

通用 `stereo_slam.launch.py` 默认保持纯视觉，EuRoC 离线流程也不启用轮速。
连接有轮速 TF 的其他机器人时可使用 `use_wheel_odometry:=true`；只有满足平地
假设时才同时设置 `wheel_planar_motion:=true`。Gazebo 的两个开关位于
`launch/gazebo_nav2.launch.py` 的 `slam` 参数中，均为 `true`。

每次启动输出目录新增 `wheel_consistency.csv`，记录视觉与轮速相机位置、
`height_error_m`、`tilt_error_rad` 和跟踪状态。使用 `start_sim.sh` 时位于
`ros2_runtime_logs/<本次运行>/output/`。这些残差用于检查约束一致性，不是相对于
Gazebo 真值的精度；完整路线仍需真值对照。旧进程不会自动使用新代码，须停止后
运行 `./start_sim.sh --build`，静止初始化，再低速走小回路重新建图。
CSV 中的轮速位置也按初始偏航转换到 map 方向，便于与视觉位置比较。

通用 `stereo_slam.launch.py` 的 `initial_map_yaw` 默认仍为 0；非零值要求
`align_to_odom=true`。该值指定建图开始时的已知地图方向，不读取 Gazebo 动态真值
反馈给估计器，也不替代视觉回环。当前仿真出生平面位置固定为原点，后续若增加
非零出生位置，还需增加对应的初始平移对齐。
该参数控制 ROS 发布坐标；核心导出的 `trajectory.txt`、`map.ply` 仍使用
SLAM 内部坐标定义，离线评估流程保持原样。

### 历史深度重投影细节

二维建图保存相机坐标系下的抽样深度，并订阅 `/visual_slam/path` 中的优化后轨迹。
图像时间与位姿时间必须一致（仅容许 1 微秒浮点转换误差）；先到达的深度等待
位姿，不能用“最新 TF”代替图像时刻的位姿。左右图像相差超过 5 毫秒时，SLAM
和建图均拒绝该对图像。SLAM 的 `map -> odom` 更新也不再回退到任意最新 TF。

轨迹发布频率由 SLAM 后端决定，静止时仍可收到历史优化结果。建图每秒检查更新：
仅追加观测时，只对新观测投射射线并增量融合；历史位姿变化超过 5 毫米或
0.001 弧度时，只重新投影发生变化的观测，再按原接纳顺序重放全部缓存栅格票，
发布完整结果，清除旧位置残留。顺序重放保留原有每帧每格一票、占据优先及
对数概率限幅规则，不使用简单减去旧票的方法。
日志中的 `Rebuilt occupancy map from ... scans using optimized poses` 表示该过程。
这修复历史地图与新位姿不一致，不保证回环本身正确或消除双目深度噪声。

为控制内存和重复观测，每移动约 8 厘米或转动 0.05 弧度保留一份建图观测。
等待队列最多 60 份。`max_mapping_scans` 默认 2000，现表示驻内存原始深度观测预算，
不再是历史总帧数上限；超出的旧点云写入本次输出目录的 `mapping-scans.XXXXXX`，
继续接纳新观测，旧帧仍可从归档读取并参与回环校正。稀疏栅格票和位姿等元数据
仍随历史增长；该预算不是进程总内存上限。归档用于本次进程运行，不是可自动恢复的
SLAM 检查点。归档读写失败会明确报错并停止建图节点，不静默丢弃历史。
诊断中的 `dropped_pending` 只统计等待位姿队列溢出。参数、诊断与合成基准详见
[历史容量与重建效率](mapping_history.md)。实时障碍点云仍使用对应图像时刻的
`odom -> camera` 做高度筛选并在相机坐标系发布，与全局地图重建解耦。

验证本次修改请重新启动 `./start_sim.sh`，沿小回路移动再回到起点。
RViz 中 Fixed Frame 设为 `map`，先关闭 Global/Local Costmap，只观察 `/map` 与
轨迹；彩色膨胀区域是导航安全距离，不能直接当作墙体位置。观察回环后的黑色
墙体是否仍出现重影，同时检查重建日志。旧运行只保存轨迹和稀疏点云，缺少每帧
双目深度，不能据此恢复该次完整二维地图；须重新运行或使用已录制的图像 rosbag。

仿真资源包括差速机器人 Xacro、左右双目相机、Gazebo Harmonic 原生差速驱动、室内场景、SLAM、占据栅格和 Nav2 一键 launch。ROS 2 与 Gazebo Transport 之间通过 `ros_gz_bridge` 传递时钟、速度、里程计、TF 和双目数据。Ubuntu 22.04 + ROS 2 Humble 使用与 Harmonic ABI 匹配的 OSRF 变体包：

```bash
sudo apt update
sudo apt install ros-humble-ros-gzharmonic
```

然后编译并启动：

```bash
cd ch13
make ros-build
source /opt/ros/humble/setup.bash
source ros2_install/setup.bash
ros2 launch myslam gazebo_nav2.launch.py
```

也可以直接运行 `make ros-sim`。启动后的 TF 职责是：Gazebo 差速驱动发布 `odom -> base_footprint`，机器人模型发布 `base_footprint -> base_link -> stereo_left_optical_frame`，视觉 SLAM 发布 `map -> odom`。先用键盘或 Gazebo 控制机器人探索并等待 `/map` 出现，再在 RViz2 中使用 `Nav2 Goal` 下发目标。

另开终端进行键盘探索：

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

只验证建图而暂不启动 Nav2：

```bash
ros2 launch myslam gazebo_nav2.launch.py use_nav2:=false
```

若 `/visual_slam/status` 持续为 `3`，表示视觉跟踪丢失；TF 警告和
跟踪状态是两条不同的诊断线索，修复 TF 并不会自动恢复视觉跟踪。
状态 `0/1/2/3` 分别为初始化、良好、较弱、丢失。初始化日志
`SLAM components ready` 只表示组件与词典加载完成，真正建图成功要看
`Initial map created with ... map points`。

在线启动会丢弃用于加载 ORB 词典的那对图像，防止把几十秒前的图像与
加载后的图像当作相邻帧。Gazebo launch 还设置 `startup_warmup_seconds=1.0`，
从加载后的首对图像开始等待 1 秒仿真时间，避免机器人刚生成、尚未落稳时建图。
这段时间状态为 `0` 是预期行为；等待进入 `1` 或 `2` 再低速移动机器人。
单关键帧 BA 同样固定参考位姿，防止初始化后世界坐标系漂移。

若状态一直为 `0`，查看 `Stereo initialization waiting` 中的检测点数、
双目匹配数和要求数量。例如 `detected=10, stereo_matches=4, required=25`
表示图像已在处理，但有效匹配不足；一直等待无法补足静止画面的纹理。
机器人已改为四轮差速驱动：左右各有前、后两个驱动轮，同侧同步，左右差速转弯。
四轮形成矩形支撑，移除了原来的后脚轮；底盘质量中心置中并下移 1.5 厘米。
名义整车重心距最近支撑边缘约 10.7 厘米，车轮圆柱惯性也按实际 Y 轴修正。
`test_stereo_robot` 检查四轮接地、重心、四个驱动关节、惯性、摩擦方向及 Nav2
轮廓覆盖，这项静态检查不能替代 Gazebo 动力学和相机视野验证。
修改机器人模型后需要停止并重启整套仿真，已有机器人不会自动更新。

四轮底盘参数集中在 `urdf/stereo_robot.urdf.xacro` 文件开头：

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `wheel_radius` | 0.07 m | 轮子半径 |
| `wheel_width` | 0.035 m | 轮子宽度 |
| `wheel_separation` | 0.34 m | 左右轮中心距离 |
| `wheel_base` | 0.22 m | 前后轮中心距离 |
| `wheel_lateral_friction` | 0.15 | 沿轮轴方向的侧向摩擦系数 |
| `wheel_longitudinal_friction` | 1.0 | 滚动方向的摩擦系数 |

采用 Harmonic 原生 DiffDrive 的多关节支持，每侧注册前、后两个轮关节；
参见 [Gazebo 官方 DiffDrive 说明](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1DiffDrive.html)。
四轮差速转向需要侧向滑移，当前模型使用沿轮轴的较低侧向摩擦，帮助原地转弯；
系数只是本场景的起始设置，并未完成真实轮胎标定。改变轴距、载荷或地面材质后
应重新核对转弯真值与轮速，四轮支撑不能替代 SLAM 漂移校正。

车身、相机和车轮的外包络仍位于原 Nav2 footprint 内，双目基线与相机高度不变。
驱动线加速度限幅为 ±0.5 m/s²，角加速度为 ±1.0 rad/s²，Nav2 的 DWB 和速度
平滑器同步使用这些值。修改尺寸时需同步核对 `config/nav2_stereo.yaml` 的
两张代价地图 footprint；修改加速度时需同步控制器与速度平滑器。

可在 ch13 目录运行独立的四轮动力学检查：

```bash
source /opt/ros/humble/setup.bash
python3 -s test/test_four_wheel_sim.py --output /tmp/myslam-four-wheel-test
```

该测试使用独立 Gazebo partition，在平地检查前进、倒车、左右转向、四轮关节状态、
轮速与模型真值及车身姿态，不加载渲染、SLAM 或 Nav2。完整流程仍用
`./start_sim.sh --build` 启动；首次使用新底盘须重新建图。
`-s` 使用系统 Python 包，避免用户目录中的 pip protobuf 与 Gazebo 消息版本冲突。

需要检查实际画面时，在仿真运行期间执行：

```bash
python3 scripts/capture_sim_stereo.py
```

左右图像保存在 `/tmp/myslam-stereo-diagnostic/left.png` 和 `right.png`。
采图工具直接读取 ROS Image 字节并使用 Python 标准库生成 PNG，不依赖
OpenCV、NumPy 图像转换或 `cv_bridge`，避免用户目录中 pip 包与 ROS 系统包的
ABI 冲突。可以先运行 `python3 scripts/capture_sim_stereo.py --check`，
只检查 ROS 消息类型是否可加载，不连接 DDS。`metadata.json` 记录图像尺寸、
编码、时间戳，以及收到的 `/visual_slam/status`；状态未收到时不写该字段。
该工具保存下一张左右图像用于检查视野，不保证两张图像严格同步；
附带的轮速里程计姿态也不能用于判断车身实际俯仰角。

关于初始化、跟踪、地图发布和 RViz 显示的故障区分，以及已确认的工程限制，
见 [仿真排查记录](simulation_review.md)。

仿真场景提供 9 张独立的程序化纹理，当前用于四面墙和四个障碍物，地面使用纯白哑光材质，
替换了单面重复棋盘格。颜色、形状大小和位置由不同固定种子生成，明暗对比
在灰度相机中也可保留；材质使用 Harmonic Ogre2 的 PBR albedo，金属度为 0、
粗糙度为 1。箱体各面共享该箱体的纹理，因此仍不能把它视为完全无歧义的真实场景。
这是一套视觉跟踪测试环境，丰富纹理不等于保证回环、轨迹精度或导航成功。

当前 `worlds/stereo_lab.world` 中的地面不加载纹理，用于排查地面纹理对双目匹配的影响。
白色材质仍受场景光照和阴影影响，不保证图像每个像素都是纯白。
缺少纹理会使地面深度难以估计，点变少不代表深度更准确，也不能保证伪障碍消失。
如需恢复纹理，在 `ground_plane` 的 `<pbr><metal>` 中添加
`<albedo_map>materials/textures/floor.png</albedo_map>`，再重新安装并重启。

保留的地面 `floor.png` 使用无规则网格的大、中、小不规则色块，旨在减少原先密集相似
方块在低分辨率双目图像中的局部匹配歧义。原图保留为 `floor_baseline.png`。
只重建地面可运行 `python3 scripts/generate_sim_textures.py --floor-only`，
然后用 `./start_sim.sh --build --mapping` 安装并启动。此调整只改变贴图，
不改变地面几何、相机或深度参数；实际改善程度仍需同一路线的对照运行验证。
若需恢复旧图，可将 `floor_baseline.png` 复制覆盖 `floor.png`，恢复上述材质引用，再重新安装并重启。

纹理位于 `worlds/materials/textures/`，随 `worlds/` 一起安装，无需联网下载。
`gazebo_nav2.launch.py` 会追加安装包的 `worlds` 到 `GZ_SIM_RESOURCE_PATH`，
保留已有搜索路径。若直接从源码启动 Gazebo，应设置相同的资源目录：

```bash
GZ_SIM_RESOURCE_PATH="$PWD/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}" \
  gz sim -r worlds/stereo_lab.world
```

纹理已生成；仅需要重建资源时运行 `python3 scripts/generate_sim_textures.py`。
该脚本只依赖 Python 标准库，修改种子后需重新安装资源。新场景必须在停止旧仿真
后重新启动才会生效。先保持静止确认状态进入 1/2，再以约 0.1 m/s、0.2 rad/s
的小速度探索，记录状态、LK 跟踪数和内点数。可用采图脚本检查箱子和墙面是否
确实出现纹理；若仍为纯色，应先检查资源加载，而不是降低初始化门限。

先在原启动终端按 `Ctrl-C` 正常停止整套仿真，然后重新加载安装环境并启动。
要保留一次完整的终端诊断，可运行：

```bash
cd ch13
source /opt/ros/humble/setup.bash
source ros2_install/setup.bash
ros2 launch myslam gazebo_nav2.launch.py use_nav2:=false use_rviz:=true \
  2>&1 | tee /tmp/myslam-gazebo-tracking.log
```

SLAM 节点的标准输出和错误输出也会写入本次 ROS launch 日志。
在已经有可靠位姿、内点接近丢失门限时，前端允许提前补充关键帧：
当前默认配置下为 21–35 个内点、距离上一关键帧至少 2 帧，并且运动至少
0.05 米或 0.0375 弧度。普通情况下仍保留 6 帧间隔；LOST 帧不会以此插入地图。
触发时日志输出 `Early keyframe`，随后检查 `new landmarks` 是否实际补到了地图点。
这解决“内点快速消耗时硬等 6 帧”的策略限制，不保证遮挡或大运动时不丢失。
重定位失败现在输出 `Relocalization rejected`：包括 ORB 数、通过词袋筛选的候选数、
最多 3D 匹配数、最多 PnP 内点数和精化/几何检查拒绝数（每 50 次限频）。
若再次丢失，检查 `Frontend status`、`Stereo frame gap`、`Find ... in the last image`、
`Outlier/Inlier` 和 `Tracking lost`，分别判断时间间隔、LK 跟踪数和 BA 内点数。
这些日志比单独的 `data: 3` 更能说明原因。仿真时间被重置后应重启 SLAM，
以免把不连续的时间和旧地图混合。规则棋盘格仍可能产生匹配歧义，
当前场景不能代表复杂环境下的跟踪可靠性。

可以用以下命令分别确认 Harmonic 与 ROS 桥接是否正常：

```bash
gz topic -l | grep stereo
ros2 topic hz /stereo/left/image_rect
ros2 topic echo /odom --once
```

这里的二维地图和离线 TSDF 网格应分别评估：前者看自由空间/障碍准确性和导航成功率，后者看三维表面完整性。当前实现仍有以下工程边界：

1. 这是固定大小 `12 m x 12 m` 的二维栅格，可在 launch 中调整范围；尚未实现滚动扩图或子地图。
2. 双目深度在弱纹理、反光和遮挡边界仍会产生噪声，当前用概率累积和高度过滤抑制，不等价于激光雷达精度。
3. Harmonic 与 Gazebo Classic 的核心命令包在 Ubuntu 22.04 上冲突；本项目只依赖 Harmonic 的 `ros_gz` 接口，不再依赖 `gazebo_ros`。

完成标准不只是“机器人能动”：应记录视觉轨迹 ATE/RPE、定位覆盖率、地图占用准确性、导航成功率、路径长度比、碰撞次数和平均规划时间。这样才适合作为简历项目的可复现实验结果。

## 11. 基本测试

```bash
cd ch13
ctest --test-dir build --output-on-failure
```

当前自动测试覆盖三角化、配置覆盖、单关键帧 BA 的参考位姿与地图点恢复、EuRoC 数据读取，以及 ATE/RPE 评估中的四元数和刚体对齐数学。算法改动后至少应执行 `make test` 和一次短序列回归，再执行完整消融。

二维地图新增 `test_occupancy_history`：检查延迟位姿、独立的历史位姿修正、旧障碍
清除、时间戳匹配、重复射线投票与缓存上限。还可以运行真实 ROS 节点的集成测试：

```bash
source /opt/ros/humble/setup.bash
source ros2_install/setup.bash
ROS_DOMAIN_ID=76 python3 test/test_occupancy_mapper_ros.py
```

请选用没有其他节点运行的 ROS 域。该测试自动启动并关闭建图节点，以合成双目
图像实际运行 SGBM，验证位姿延迟到达后可建图，以及只修正历史位姿时墙体移动
5 米且旧占据格被移除；不启动 Gazebo，也不发送机器人控制指令。

## 12. 作为简历项目展示

建议项目标题使用“基于光流前端与 ORB 场所识别的双目 SLAM 系统”，重点展示以下可验证内容：

1. 系统结构：网格 GFTT + 双向 LK、局部 BA、ORB/DBoW3 重定位与回环、位姿图、全局 BA、TSDF 网格。
2. 工程能力：CMake/Makefile 一键构建，headless 运行，命令行配置覆盖，固定随机种子，自动测试和消融脚本。
3. 评估能力：TUM 轨迹导出、EuRoC 真值坐标转换、SE(3) 对齐、ATE/RPE、轨迹覆盖率和 HTML 可视化报告。
4. 诚实结论：当前全局 BA 的 ATE 略优但 RPE 变差，下一步工作是定位回环信息矩阵、全局 BA 外点和长时间 LOST 问题，而不是只展示最好看的网格截图。

面试演示时依次打开 `output_headless/report/index.html`、`output_ablation_fair/index.html` 和 `output_headless/dense_mesh.ply`，再结合 `statistics.txt` 解释精度、覆盖率、速度及失败案例。

