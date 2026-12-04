# ch13 双目视觉惯性 SLAM

这个项目可以在 Gazebo 里用双目相机和 IMU 建图，也可以用 EuRoC 数据比较 VINS-Fusion 与官方 ORB-SLAM3。Gazebo 支持手动建图、自动路线建图和加载已保存的地图导航。

## 从这里开始

以下命令都在 `ch13` 目录执行。

```bash
cd ~/slambook2-master/ch13
```

| 我想做什么 | 运行命令 | 去哪里找结果 |
|---|---|---|
| 键盘开车建图，退出时导出稠密点云 | `./run.sh sim --mapping --dense` | `results/latest-simulation/` |
| 让机器人用 VINS-Fusion 自动建图 | `./run_mapping_route.sh` | `results/mapping-route/` |
| 用 ORB-SLAM3 跑相同路线 | `./run_mapping_route_orb.sh` | `results/mapping-route-orb/` |
| 在线建图，同时使用 Nav2 | `./run.sh sim` | `results/latest-simulation/` |
| 在建好的地图上跑 Nav2 | `./run.sh sim --map maps/stereo_lab_20261118_181004.yaml` | 在 RViz 看定位、代价地图和规划路径 |
| 一键比较 EuRoC 的 VINS 和 ORB，两种传感器模式都跑 | `./run_euroc_suite.sh` | `results/latest-euroc-suite/report.html` |
| 查磁盘和结果目录占用 | `./run.sh storage` | 终端显示 |

### 首次使用或改过源码

已有可用的编译结果时，可以直接运行上表的命令。当前仿真使用 ROS 2 Humble、Gazebo Harmonic 和 RViz2，在线导航和旧图导航使用 Nav2，仿真地图保存使用 Nav2 的地图保存工具。

```bash
./run.sh build                       # 编译安装 myslam、VINS 适配和离线程序
CH13_RUN_DIR="$(mktemp -d)" ./start_sim.sh --check  # 检查仿真环境，记录放临时目录
./run.sh euroc all --video --check    # 检查三组数据、离线程序和视频依赖
```

需要重新编译 ORB 时，用以下命令。官方源码、词典与构建产物在 `../3rdparty/ORB_SLAM3/`。该目录的 `CH13_UPSTREAM.json` 记录源码提交，`CH13_ADAPTATION.patch` 记录兼容改动。

```bash
./run.sh orb-build                          # 官方 ORB 库和 EuRoC 程序
./run_mapping_route_orb.sh --build          # 单独编译 ORB 仿真适配节点
./run.sh orb all --mode both --check        # 检查 ORB 离线程序、词典与数据
```

## Gazebo 建图和导航

### 自动跑路线

先用前 3 个航点检查启动、跟踪和保存，再跑全程。

```bash
./run_mapping_route.sh --limit 3 --no-rviz
./run_mapping_route_orb.sh --limit 3 --no-rviz

./run_mapping_route.sh
./run_mapping_route_orb.sh
```

两套入口均为双目＋IMU，复用同一场景、23 个航点和深度建图参数。默认启动 Gazebo 服务端并在 RViz 看图；加 `--gazebo-gui` 可同时观察机器人运动。ORB 起步时会先面向近处纹理短距离往返，完成惯性初始化后回到起点。这段观测也会进入 ORB 的地图。两次仿真的实际传感器帧与停留时长可能不同，适合先比较地图形状和跟踪稳定性。同一序列上的轨迹精度对照见 [EuRoC 回放与评测](#euroc-回放与评测)。

- 改航点时复制 [默认路线](config/stereo_lab_mapping_route.json)，用 `--route 配置路径 --check` 检查，再去掉 `--check` 跑。机器人在观察点转向目标，等待双目深度和 SLAM 位姿配对。
- 跑完会自动保存。中途按一次 `Ctrl+C`，等待终端打印保存路径。先看 `status.json`，再看 `waypoints.csv` 最后一行确认完成进度。停止时可能已保存可查看的局部地图。
- 本机已有 [VINS 完整 23 点结果](results/mapping-route/20261125-163708-jkrlh225/status.json)；[ORB 长路线结果](results/mapping-route-orb/20261126-151028-syb9ilxu/status.json)完成了前 21 点，随后日志记录图像时间戳跳变与 IMU 重置。复查这次运行可从同目录的 `console.log` 开始。

航点坐标、速度和保存规则见 [路线配置说明](docs/mapping_route.md)。两种估计器的轨迹文件与格式见 [ORB 仿真对照说明](docs/orb_mapping_route.md)。

### 手动开车建图并保存

1. 启动仿真主终端。需要 Nav2 同时参与规划时，省略 `--mapping`。
2. 等机器人与地图出现，SLAM 状态稳定为 `1` 后开始移动。可以用自动打开的键盘终端，也可另开终端运行 `./run.sh teleop`。用 `./run.sh diagnose` 查看跟踪、深度与地图重建。
3. **仿真还在运行时**，另开一个终端保存二维地图。然后在仿真主终端按一次 `Ctrl+C`，等待稠密点云和报告写完。

```bash
# 仿真终端
./run.sh sim --mapping --dense

# 另一个终端，仿真仍在发布 /map
./run.sh save-map                     # 文件名自带时间戳
./run.sh save-map --output maps/我的房间  # 也可给一个不带扩展名的前缀

# 仿真停止后看本次手动建图输出
meshlab results/latest-simulation/output/dense_map.ply
./run.sh open results/latest-simulation
```

保留地图 YAML 和 YAML 中 `image:` 指向的图像文件。需要改常规仿真的输出目录时，加 `--output 目录`。VMware 里的 Gazebo 黑屏时，可在手动仿真命令末尾加 `--software-rendering`，软件渲染可能降低速度。默认手动仿真用 VINS-Fusion，`./run.sh sim --myslam` 可对照原 ch13 后端。旧入口 `./start_sim.sh` 也可继续使用。

### 切换建图深度模式

编辑 [config/mapping_depth.yaml](config/mapping_depth.yaml) 里的 `mapping_depth_mode`，`legacy` 为原版，`edge_consistency` 为新版。保存后结束当前建图，再正常开一次新运行即可。手动建图和两种估计器的自动路线都读取这个设置，每轮结果独立保存。

下面的命令行选项只覆盖本次运行，方便临时做对照：

```bash
# 手动建图，同时保存三维点云
./run.sh sim --mapping --dense --depth-mode edge_consistency
./run.sh sim --mapping --dense --depth-mode legacy

# 同一条自动路线也可以切换，两种 SLAM 后端都支持
./run_mapping_route.sh --depth-mode edge_consistency
./run_mapping_route_orb.sh --depth-mode edge_consistency
```

`edge_consistency` 为全局二维地图和 PLY 启用边缘候选。局部有同层像素支持且通过左右检查的边缘点，以及深度对视差误差较敏感的点，先用近期不同视角的深度图复核。需要至少 8 cm 的横向视角间距，并检查重投影处的深度是否一致。候选得到确认后才参与全局栅格投票和点云导出。切换选项适用于在线建图。近距离避障仍使用实时深度链路。

手动运行的 `manifest.json`、自动路线的 `status.json` 和启动日志都记录所选模式。可在运行时用 `ros2 param get /stereo_occupancy_mapper mapping_depth_mode` 读取配置。`/stereo/depth/diagnostics` 的 `mapping_candidates` 是本帧候选数，`/mapping/diagnostics` 的 `confirmed_depth_points` 是本次地图更新确认的点数。

### 加载旧地图并导航

结束原来正在建图的仿真，再运行下面的命令。可把 YAML 换成任一次自动路线输出的 `map.yaml`，同时保留其 `map.pgm`。

```bash
./run.sh sim --map maps/stereo_lab_20261118_181004.yaml
```

1. 等 RViz 显示地图和机器人、Nav2 就绪。若机器人在旧图上的初始位置或朝向明显有偏差，用 **2D Pose Estimate** 标出当前实际起点和朝向。
2. 定位稳定后，在可通行区域用 **Nav2 Goal** 点击并拖出目标朝向。展开 **Global Navigation Plan**、**Local Navigation Plan** 和代价地图查看规划与避障。
3. 旧地图作为全局规划的底图。机器人仍用双目深度定位和感知新障碍，局部代价地图会随当前观测更新。AMCL 使用由双目深度投影出的测距数据与旧图匹配，轮速里程计负责运动预测。

## EuRoC 回放与评测

数据目录是 `V1_01_easy/`、`V1_02_medium/`、`V1_03_difficult/`。输入为左右图像序列、IMU CSV 和评测真值。建议先短回放检查流程，再跑完整序列看精度。

### 一键跑对照

```bash
./run_euroc_suite.sh                 # V1_01_easy，VINS 和 ORB 都跑
./run_euroc_suite.sh orb V1_02_medium  # 只跑 ORB，换成中等难度
./run_euroc_suite.sh vins all         # 只跑 VINS，覆盖三组数据
```

每种算法都会顺序运行纯双目和双目＋IMU。ORB 在桌面环境会打开原生特征窗口和 Pangolin 位姿、稀疏点云窗口。VINS 在每个模式跑完后导出特征、位姿与稀疏点云的 MP4 动画。只需要后台出结果时加 `--headless`。想先检查流程，可以加 `--max-frames 240`，这类短跑结果用于验收流程。

终端会打印本次 `report.html` 的完整路径，也可以打开 `results/latest-euroc-suite/report.html`。报告含两种模式的 ATE、1 秒 RPE、位姿输出比例、共有时刻对照和全部产物链接。共有时刻对照只用所选有效轨迹都输出位姿的时刻。

每个模式写入 `results/euroc-suite/本次运行/算法/序列/模式/`。其中 `dense_map.ply` 是三维点云，`topdown.png` 是 EuRoC 点云的二维俯视图，`dense_mesh.ply` 是 TSDF 网格。点云和俯视图对齐到 EuRoC 真值坐标，TSDF 网格使用各估计器的输出坐标。需要二维导航栅格时用 [Gazebo 建图](#gazebo-建图和导航) 生成 YAML 和 PGM。

第一次使用可以在命令末尾加 `--check`。完整序列的两种模式都会重建点云和网格，耗时与磁盘开销随序列长度增加。可以用 `--output 目录` 存到其他磁盘。

### 三组视频与稠密点云对照

```bash
./run_euroc_suite.sh vins all --sensor-mode imu --compare-depth
```

每组只跑一次 VINS 双目＋IMU，生成一份特征与位姿 MP4。点云阶段复用该组轨迹、建图帧和 SGBM 视差，同时重建 `legacy` 和 `edge_consistency`。打开终端输出的 `report.html`，在「稠密点云深度模式对照」中下载两份 PLY，比较中位误差、P95、固定区域覆盖率和处理耗时。报告还提供同尺度俯视图、`depth_comparison.csv` 和上次对照报告的链接（有旧报告时）。运行目录各自保存。

EuRoC 对照只有在加 `--compare-depth` 时才同时生成两版。平时运行按 [config/mapping_depth.yaml](config/mapping_depth.yaml) 选择主点云，或用 `--depth-mode legacy` / `--depth-mode edge_consistency` 临时覆盖。对照模式里，`dense_map.ply` 是设置选中的主点云，另一份文件的名字含模式。TSDF 仍使用原有独立融合流程。

可以先用同一条命令加 `--check` 检查三组序列，或将 `all` 换为 `V1_01_easy` 并加 `--max-frames 240` 短跑。把 `vins` 换成 `orb` 可用 ORB-SLAM3 的位姿做同样的稠密点云对照。ORB 在桌面显示实时窗口，VINS 导出 MP4。要重跑原先四项轨迹组合，使用 `./run_euroc_suite.sh both all --compare-depth`。

### Fast-FoundationStereo 与 SGBM 对照

这条入口复用已有的 EuRoC 轨迹和建图帧。默认选择最近一次套件报告中的 `V1_01_easy`、ORB-SLAM3、双目＋IMU。想指定之前的某一组，可以加 `--source results/euroc-suite/运行目录/orb/V1_02_medium/imu`。想先试少量图像，可以加 `--max-pairs 12`。

1. 在 ch13 准备图像包。终端会打印 `results/depth-model/` 下的具体目录。

   ```bash
   ./run_depth_model.sh prepare
   ```

2. 选择一个模型后端。在虚拟机里可以用 ONNX Runtime CPU。在 ch13 运行下面的命令。默认读取 `results/depth-model/models/` 下的 [NVIDIA 官方动态尺寸 ONNX 文件](https://huggingface.co/nvidia/c-fast-foundationstereo/blob/main/onnx/c_fast_foundationstereo_bp2_dynbatch_dynhw.onnx)，也可用 `--onnx` 指定路径。

   ```bash
   ./run_depth_model.sh infer '/准备步骤打印的图像包路径'
   ```

   有 NVIDIA CUDA 时也可以用 PyTorch。在 GPU 机器安装 [Fast-FoundationStereo 官方推理环境](https://github.com/NVlabs/Fast-FoundationStereo#environment-setup)，下载预训练权重。把图像包放到这台机器上，在包目录运行下面的命令。默认找 `weights/23-36-37/model_best_bp2_serialize.pth` 和同目录的 `cfg.yaml`，也可通过 `--weights` 指定权重。

   ```bash
   python3 infer_fast_foundation.py --repo '/官方 Fast-FoundationStereo 仓库路径'
   ```

3. 在 ch13 执行以下命令并打开终端给出的 `report.html`。如果推理在另一台机器上完成，把 `predictions/` 复制回原图像包。

   ```bash
   ./run_depth_model.sh compare '/准备步骤打印的图像包路径'
   ```

报告给出原版 SGBM、SGBM＋边缘一致性过滤和 Fast-FoundationStereo 三份 PLY、同尺度俯视图，以及中位误差、P95、覆盖率和耗时。三组使用相同的双目帧、位姿、深度范围和体素大小。模型前向耗时和点云融合耗时分别记录。这条入口评测 EuRoC 稠密点云。

### 按需单独运行 VINS-Fusion



```bash
./run.sh euroc V1_02_medium --max-frames 120 --video
./run.sh euroc V1_02_medium                 # 完整单组，只生成轨迹和诊断
./run.sh euroc all --compare --video        # 三组，双目＋IMU与纯双目对照
./run_euroc.sh                             # 三组双目＋IMU，生成动画
./run_euroc.sh V1_02_medium --compare
./run.sh open results/latest-euroc
xdg-open results/latest-euroc/V1_02_medium/replay.mp4
```

`replay.mp4` 同时展示特征跟踪画面、相机位姿和稀疏点云。需要把大输出写到其他磁盘时，可以加 `--output "$HOME/slam-results/euroc"`，每次运行会建独立子目录。

### 按需单独运行 ORB-SLAM3

```bash
./run.sh orb V1_02_medium --max-frames 400      # 短回放
./run.sh orb V1_02_medium --mode both          # 同一组跑双目＋IMU和纯双目
./run.sh orb all --mode imu                    # 三组双目＋IMU
./run.sh orb V1_02_medium --viewer             # Pangolin 窗口
./run.sh open results/latest-orb
```

`--mode stereo` 单独跑纯双目。ORB 离线结果按 `序列名/imu/` 与 `序列名/stereo/` 写入，包含日志、官方原始轨迹、统一到机体坐标系的 `trajectory_body_final.tum` 和指标。

想在同一组输入上比较 VINS 和 ORB，先生成包含同序列与同模式的 VINS 结果，再把 VINS 运行目录传给 ORB。

```bash
./run.sh euroc V1_02_medium --compare
./run.sh orb V1_02_medium --mode both --vins-run results/latest-euroc
```

也可使用已有的 `/home/tjg/文档/ChatGPT/slam/EuRoC-VINS-5vqk6v/verified`。参考运行有 `input.txt` 时，ORB 使用记录的图像区间。对照误差基于双方共有的相机时刻，采用保持尺度的 SE(3) 对齐，同时看跟踪覆盖率和位姿空缺。ORB 导出的是最大子地图，低覆盖率也可能来自子地图选择。短回放适合验收流程，完整序列用来比较精度。

### 排查 ORB-SLAM3 位姿跳变

```bash
./run.sh orb V1_02_medium --mode imu
```

结束后在 `results/latest-orb/report.html` 打开「逐帧位姿诊断」。一键 EuRoC 对照也在每个 ORB 条目的产物栏给出同一诊断链接。

- `orb_tracking.csv` 记录每次双目跟踪结束时的位姿、状态、特征数、未标为外点的地图关联数和本次送入的 IMU 样本数。无有效位姿时保留时间和状态。
- `orb_keyframe_updates.csv` 记录局部 BA、IMU 初始化、回环、地图合并和全局 BA 实际修改关键帧时的前后位姿。用 `phase_id` 查看同一轮优化，用 `elapsed_s` 对照实际执行先后。
- `orb_pose_anomalies.csv` 和诊断图按图像时间比较实时跟踪位移、最终导出位移和参考位移。当前以相邻帧位移达到 0.25 m 为候选。对于 `V1_02_medium` 的历史案例，先看输入起点后的 28–34 秒。最终才出现的跳变和相关关键帧更新可以缩小排查范围，还要结合日志判断正常回环与异常修正。

### 指标在哪里看

| 想看什么 | 打开哪一个文件 |
|---|---|
| 本次是否跑完、实际参数与输入 | 运行目录的 `manifest.json`。自动路线看 `status.json` 和 `route.json` |
| 轨迹总览、精度与诊断图 | `report.html`。自动路线的轨迹和地图直接从产物打开 |
| 全局轨迹误差、局部运动误差 | `trajectory_metrics.csv` 查看 ATE 和 RPE，结合序列的 `metrics.json` 看覆盖率 |
| 掉跟踪、深度、地图卡顿 | VINS 回放看 `序列名/imu/diagnostics/`，手动仿真看 `diagnostics/`，自动路线看 `console.log` 和 `waypoints.csv` |
| 前端、后端残差、IMU 零偏与耗时的汇总 | VINS 的 `diagnostics_summary.csv`、`diagnostics_summary.json`、`plots/` |
| 候选异常时间戳、资源占用 | `anomaly_candidates.csv`、`resources.csv`，用它们和逐帧日志交叉检查 |

VINS 的 1 秒 RPE 不跨过大于 0.35 秒的位姿空缺。先看原始 VIO 的 RPE，再对照前端和后端指标判断误差从哪一段开始。离线耗时用于比较该次回放的处理负载，实时帧率在仿真或实机单独测。普通仿真报告在没有真值关联时不会输出 ATE。指标解释见 [诊断说明](docs/diagnostics.md)。

## 二维地图、点云和 TSDF 在哪里

| 类型 | 文件 | 如何打开 |
|---|---|---|
| 仿真二维占据地图 | 手动保存到 `maps/`，自动保存到 `results/mapping-route*/本次运行/map.yaml` 和 `map.pgm` | `./run.sh sim --map 路径/map.yaml`，在 RViz 查看 |
| 仿真三维稠密点云 | 本次运行目录下的 `output/dense_map.ply` | `meshlab 路径/dense_map.ply` |
| EuRoC VINS 双目稠密点云 | `results/euroc/本次运行/序列名/stereo_dense_map.ply` | MeshLab |
| EuRoC ORB 双目稠密点云 | `results/orb/本次运行/序列名/imu/orb_stereo_dense_map.ply` | MeshLab |
| EuRoC VINS TSDF 网格 | `本次运行/tsdf/序列名/dense_mesh.ply` | MeshLab，按三角面查看 |
| EuRoC ORB TSDF 网格 | `本次运行/tsdf/序列名/imu/dense_mesh.ply` | MeshLab，按三角面查看 |

仿真默认 RViz 是二维俯视，适合看导航栅格。仿真导出的 `dense_map.ply` 是按 5 cm 体素合并的三维 XYZ 点云。EuRoC 的 `tsdf` 则根据双目深度和轨迹融合出有三角面的三维网格。

```bash
./run.sh euroc V1_02_medium --dense
./run.sh euroc V1_02_medium --tsdf
./run.sh orb V1_02_medium --dense

# 复用之前保存的轨迹，按需补建点云或网格
./run.sh orb-dense results/latest-orb --sequence V1_02_medium
./run.sh tsdf results/latest-orb --sequence V1_02_medium
./run.sh tsdf results/latest-euroc --sequence V1_02_medium

# 由已有记录补导出 VINS 动画或重建报告
./run.sh video results/latest-euroc --sequence V1_02_medium
./run.sh report results/latest-euroc
```

以上补生成命令要求指定的运行目录包含对应序列。ORB 纯双目模式加 `--mode stereo`，产物位于 `stereo/`。补动画需要已有 `imu/feature_tracks.csv`，否则用 `euroc --video` 重跑该组。完整序列的点云或网格需要完整回放的轨迹。

## 项目目录与参数

| 要查或要调的内容 | 路径 |
|---|---|
| Gazebo 车身尺寸、四轮、相机安装角度、相机渲染范围和 IMU | [urdf/stereo_robot.urdf.xacro](urdf/stereo_robot.urdf.xacro) |
| 墙面、箱子、圆柱体和场景纹理 | [worlds/stereo_lab.world](worlds/stereo_lab.world) |
| 仿真 VINS 相机内参、双目外参和 IMU 噪声 | [config/vins_fusion/](config/vins_fusion/) |
| 仿真 ORB 相机、IMU 和 ORB 特征参数 | [config/orb_gazebo_stereo_imu.yaml](config/orb_gazebo_stereo_imu.yaml) |
| 二维栅格分辨率、深度范围、视差置信度和历史容量 | [launch/gazebo_nav2.launch.py](launch/gazebo_nav2.launch.py) 中的 `occupancy_mapper`，处理代码在 [app/stereo_occupancy_mapper.cpp](app/stereo_occupancy_mapper.cpp) |
| Nav2 机器人轮廓、速度、规划和代价地图 | [config/nav2_stereo.yaml](config/nav2_stereo.yaml) |
| 自动路线航点和观察方向 | [config/stereo_lab_mapping_route.json](config/stereo_lab_mapping_route.json) |
| RViz 的地图、轨迹和导航界面 | [rviz/mapping_nav2.rviz](rviz/mapping_nav2.rviz) |
| 原版 ch13 的前端、后端和回环 | [src/](src/)、[include/](include/)、[config/ros2_stereo.yaml](config/ros2_stereo.yaml) |
| 现用估计器适配与离线工具 | [vins_adapter/](vins_adapter/)、[orb_adapter/](orb_adapter/)、[tools/euroc/](tools/euroc/) |

如果想调相机看得多远，渲染远端是 URDF 的 `clip/far`。栅格里能用到的距离还受 `max_depth`、左右一致性和 `max_depth_uncertainty` 限制。改了主包的场景、URDF 或参数后，用 `./run.sh build` 更新安装目录再启动。改 ORB 适配源码后用 `./run_mapping_route_orb.sh --build`。改自定义路线 JSON 可直接重跑。

## 结果管理和故障排查

每次运行都会打印本次结果的绝对路径。`latest-euroc-suite`、`latest-euroc`、`latest-orb`、`latest-simulation` 是对应入口的最近运行链接。自动路线用终端打印的目录和其中的 `status.json` 查结果。

```bash
./run.sh storage
du -sh results/mapping-route results/mapping-route-orb
./run.sh storage --prune --keep-last 3
./run.sh storage --root results/simulation --prune --keep-last 3
./run.sh storage --root results/euroc-suite --prune --keep-last 3
```

`storage --prune` 先预览。确认列表后，再对相同命令加 `--apply`。清理范围是带 `ch13-run-v1` 清单的未保护、已结束运行。可以将要保留的运行在 `manifest.json` 里的 `pinned` 设为 `true`。自动路线只有 `status.json`，由自己挑选需要留存的运行目录。旧参考结果、数据集以及 `maps/` 应保留。

| 现象 | 先看什么 |
|---|---|
| RViz 没收到地图 | 看仿真是否完成初始化、`/map` 是否开始发布。单独打开 RViz 看保存的地图时，Map 话题用 `/map`，Durability 用 `Transient Local` |
| RViz 有图但没有规划路径 | 确认启动的是带 Nav2 的仿真或旧图导航，定位稳定后用 **Nav2 Goal**；自动路线入口负责建图 |
| 墙歪、重影或灰色区域多 | 在 RViz 暂时收起代价地图，检查原始 `/map`、估计轨迹和深度日志，优先确认时间戳、位姿漂移和深度有效范围 |
| 自动路线中途停止 | 看 `status.json`、`waypoints.csv` 最后一行和 `console.log`。若已输出地图与点云，可查看停止前的覆盖区域 |
| 只想保留轨迹与指标 | EuRoC 先用默认回放，需要动画、点云或网格时再加 `--video`、`--dense`、`--tsdf` |

旧 EuRoC 参考目录是 `/home/tjg/文档/ChatGPT/slam/EuRoC-VINS-5vqk6v/`，其中 `verified/`、`animations/`、`tsdf/` 分别包含已核验的基线、动画和网格。项目内更早的历史输出见 [迁移清单](results/legacy/migration.json)。需要重新加载完整回环图时，才启用 `--keep-keyframe-cache`，或用 `./run.sh storage --restore-cache /完整路径/pose_graph` 恢复有校验清单的历史缓存。

继续阅读 [VINS-Fusion 接入](docs/vins_fusion.md)、[建图排查流程](docs/mapping_workflow.md)、[历史观测和地图重建](docs/mapping_history.md) 或 [原 ch13 研究代码和旧命令](docs/legacy_usage.md)。
# SLAM-
# SLAM-
