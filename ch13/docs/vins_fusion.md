# 官方 VINS-Fusion 接入

## 来源与实现范围

安装脚本从 HKUST 官方 VINS-Fusion 获取固定提交
`be55a937a57436548ddfb1bd324bc1e9a9e828e0`，解压至仓库根目录的
`3rdparty/VINS-Fusion`。下载来源与归档校验值记录在 `UPSTREAM_ARCHIVE.json`。
上游源码保持原样，兼容版本在构建时另行生成。

官方版本使用 ROS 1。本项目编译它的相机模型、双目惯性估计器、IMU 预积分、
滑窗优化、边缘化、BRIEF 词袋回环和位姿图优化，通信适配为 ROS 2 Humble。
不依赖 ROS 1 安装或 ros1_bridge，也没有把原 ch13 估计器改名作为 VINS。

`vins_adapter/prepare_upstream.py` 在构建目录生成兼容副本：

- ROS 时间和消息指针类型转换；少量 ROS 1 API 用原生 ROS 2 publisher/subscriber 实现。
- OpenCV 4 旧常量兼容；Ceres 2.0 使用系统现有依赖。
- 上游的 world/body/camera TF 可视化发布由现有机器人 TF 结构接管。
- 仿真出生后，输入先等待 1 秒仿真时间，过滤自由落体及落地冲击。首轮试验已确认
  不过滤时平均初始化加速度接近 0，会导致重力方向错误及静止漂移。
- 工作线程响应 ROS 退出；停线程后自动保存官方位姿图，增加回环/优化日志。

兼容补丁为构建目录及安装目录中的 `ros2_compatibility.patch`。没有更改上游的
预积分、投影残差、边缘化或求解目标来强行贴合 Gazebo 真值。
官方源码及其兼容副本遵循原 GPL v3 许可；原项目代码的 MIT 许可记录继续保留。
源码、安装目录均保留官方许可证和来源信息。

## 启动与配置

```bash
cd ch13
./start_sim.sh --build   # 第一次或改源码/配置后
./start_sim.sh           # 已编译安装后，默认完整 VINS + Nav2 + RViz
./start_sim.sh --teleop  # 另开终端低速控制
```

直接 launch：

```bash
source /opt/ros/humble/setup.bash
source ros2_install/setup.bash
ros2 launch myslam gazebo_nav2.launch.py slam_backend:=vins_fusion
# 对照原双目与轮速融合：
ros2 launch myslam gazebo_nav2.launch.py slam_backend:=myslam
```

每次只选一个估计器。默认入口保留 Gazebo、四轮机器人、双目、IMU、二维建图、
官方回环、Nav2 全局/局部规划及代价地图、RViz。`--mapping` 关闭 Nav2，仅用于
独立建图排查；默认启动无需该参数。

配置文件：

| 文件 | 内容 |
| --- | --- |
| `urdf/stereo_robot.urdf.xacro` | 四轮模型、200 Hz 六轴 IMU、20 Hz 双目 |
| `config/vins_fusion/stereo_imu.yaml` | 官方估计器参数、相机到 IMU 外参、IMU 噪声权重 |
| `config/vins_fusion/left.yaml`、`right.yaml` | 官方 PINHOLE 模型的相机内参 |
| `launch/vins_fusion.launch.py` | 每次运行配置、估计器、回环及建图适配层 |
| `config/nav2_stereo.yaml` | 导航控制、机器人轮廓与代价地图 |

机体坐标为 `imu_link`，与底盘坐标轴一致。相机光学轴与底盘轴不同，外参明确
包含旋转和 `(0.19, ±0.05, 0.10)` 米平移。基线为 0.10 米，图像为 320×240。
测试将配置与实际展开的 URDF 交叉比较，检查左右相机方向、平移和投影内参。
改变相机位置、基线、分辨率或 FOV 后，需要同步修改标定并重新验证。

Gazebo IMU 包含噪声，算法只消费角速度和包含重力的加速度，不消费仿真的绝对
姿态四元数。当前噪声权重是起始配置，尚不是实物 IMU 标定结果。

## TF 与地图

轮速保留 `odom -> base_footprint`，机器人模型发布底盘到 IMU/相机的固定关系。
VINS 建图适配层唯一发布 `map -> odom`。轮速用于导航的连续局部坐标系和首次
地图对齐；本次没有向官方 VINS 估计器加入轮速因子。

`spawn_yaw` 同时作为地图初始航向，保持与 Gazebo world 方向一致。Gazebo 真值
仅在验收程序中读取，不作为 VINS 输入；两个窗口的观察视角仍可不同。

`vins_mapping_bridge` 负责：

- 接收 `/vins_estimator/odometry`、`keyframe_pose` 和官方
  `/loop_fusion/pose_graph_path`，正确处理 IMU 位姿与左相机位姿的差别。
- 为左图像时间戳生成相机历史位姿；只在前后估计均存在且间隔不超过 0.2 秒时
  做平移和四元数插值，禁止用最新位姿替代任意历史图像。
- 按官方优化关键帧计算回环校正，并插值校正中间观测，重新发布完整历史轨迹。
  这是适配层对中间图像的近似校正，不等于官方求解器直接优化了每一帧。
- 发布原建图接口 `/visual_slam/path`、`/visual_slam/odometry`、`status`，保留
  深度过滤、历史栅格重建和 Nav2 接口。完整历史轨迹以 transient-local QoS 发布。

`status=1` 表示持续收到有效 VINS 估计，`3` 表示估计时间戳已超时；它不是原
ch13 的特征点内点数量判据，也不证明精度。更多计数见 `/vins/diagnostics`。
其中 `optimized_keyframes` 是匹配到的位姿图关键帧数，不能当成已发生的回环次数；
真实接受回环与全局优化的次数由 `VINS loop accepted` / `VINS pose graph optimized`
日志及诊断终端分别计数。

## 输出与保存

每次运行仍使用独立的 `ros2_runtime_logs/sim-*/output`，包含：

- `vins_config/`：本次实际配置与相机标定。
- `vio.csv`：官方原始 IMU 位姿/速度结果，使用 VINS 自己的世界坐标。
- `vio_loop.csv`：官方回环关键帧结果。
- `pose_graph/`：正常退出时保存的官方位姿图、BRIEF 描述子与关键点。
- `vins_camera_trajectory_map.txt`：适配层正常退出时保存的 ROS map 坐标左相机轨迹。

默认 `save_image=0`，不弹出上游调试图像窗口、不额外保存关键帧 PNG。
描述子、关键点与位姿图仍保留；复用已有视觉地图还需要专门配置加载路径和定位
流程，本次入口不会自动把上次的二维地图或视觉位姿图加载进来。

二维导航地图仍需在仿真运行时保存：

```bash
source /opt/ros/humble/setup.bash
source ros2_install/setup.bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f maps/stereo_lab \
  --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0
```

## 验证

- 官方估计器与回环模块已成功编译安装，原 ch13 估计器可继续切换。
- 几何/标定、历史位姿插值与回环重投影、Nav2 配置、诊断解释检查通过。
- ROS 合成接口测试覆盖初始航向、IMU 到光学帧外参、图像时刻插值、历史回环
  校正、TF、超大间隔拒绝和轨迹保存；估计器本身另由 Gazebo 实测验证。
- 独立四轮/IMU 动力学试验确认约 200 Hz 输出，静止 Z 加速度约 9.802 m/s²；
  左转陀螺积分与实际车身转角差约 0.00010 rad。
- 首次完整仿真暴露出生自由落体的初始化问题；加入落地等待后，初始化平均加速度
  恢复至约 9.795 m/s²。ROS 2 全局发布者和工作线程的退出生命周期也已修复。
  独立退出回归确认两个官方节点返回 0；完整仿真 AGFMAf 的估计器、回环和建图
  适配节点也均正常退出，并保存了官方位姿图。
- 完整仿真 iZ4tU3 的低速前进/左转/倒车采样中，最大平面误差约 7.6 mm、航向
  误差约 0.38°；运动后只读静止复测正常退出。首次采样工具的 Gazebo 订阅清理
  异常已修复。这一轮随后发现了相机主点的半像素配置偏差，已按实际 CameraInfo
  修正为 `(160, 120)`，最终配置另行复测。
- 最终标定版本 `sim-20261114-010312-FVrr66` 的运动验收正常返回 0，185 份同步
  采样的最大平面误差为 0.00990 m、最大航向误差为 0.671°、最大倾斜为 0.186°；
  运动前静止阶段的最大平面误差为 0.000126 m。图像位姿历史已有 601 帧，位姿图
  关键帧匹配数为 17。报告为本次运行的 `diagnostics/vins_motion.json`，原始同步
  样本为同目录 `vins_motion_samples.json`。这些都是短路线结果，不能外推到整房间。
  最终版本也成功发布 11 点 Nav2 路径，两个代价地图有效；二维验收地图为本次
  目录的 `maps/vins_verified.yaml` / `.pgm`。当前完整仿真保持运行，机器人已停车。
- 同次运行 Nav2 成功发布 11 点路径，全局/局部代价地图为 240×240 / 60×60；
  二维地图保存通过。验收数据在各运行目录 `diagnostics` 中，构建、退出回归和
  来源完整性记录在 `ros2_log/vins-adaptation`。289 份上游文件与官方归档逐字节一致。
- 以上属于接口、初始化及短距离验证，尚不能宣称长路线漂移已消除，或实际空间
  回路已验证。短测试未覆盖官方检测器的完整回环路线。

显示环境另有已观察到的限制：VMware 的 RViz/Mesa 在初始化时曾记录 GLSL 链接
提示，关闭窗口时曾返回 -11；本次没有修改 RViz/Mesa。应分别查看 RViz 进程与
VINS 节点日志，不能把显示进程的退出错误当作估计器丢失或位姿图保存失败。

可复测：

```bash
source /opt/ros/humble/setup.bash
source ros2_install/setup.bash
ctest --test-dir ros2_build/myslam --output-on-failure \
  -R 'test_vins|test_stereo_robot|test_nav2_config|test_mapping_diagnostics'
ROS_DOMAIN_ID=105 ROS_LOCALHOST_ONLY=1 python3 -s test/test_vins_mapping_bridge_ros.py
ROS_DOMAIN_ID=107 ROS_LOCALHOST_ONLY=1 python3 -s test/test_vins_shutdown_ros.py --output /tmp/vins-shutdown-test
python3 -s test/test_four_wheel_sim.py --with-imu --output /tmp/vins-imu-test
# 完整仿真运行时，只读同步真值检查（默认静止观察）：
python3 -s scripts/validate_vins_sim.py --run-dir ros2_runtime_logs/本次目录
```

验收脚本 `--motion` 会下发少量低速运动，使用时需保持当前机器人附近区域空闲，
并停止键盘或其他导航速度来源。短测试不能代替全房间路线、回环正确性和长时间
鲁棒性评估。
