# Gazebo 与 RViz 的初始方向对齐

原行为：Gazebo 按 `spawn_yaw=0.5` 弧度生成机器人，而差速里程计以出生方向
作为零航向。ROS 节点只将 SLAM 对齐 odom，导致 RViz 的 map 中机器人初始
航向为零，与 Gazebo world 中约 28.65° 的航向不一致。

现在 Gazebo launch 把同一个 `spawn_yaw` 传给节点的 `initial_map_yaw`。
初始化只计算一次：

```
T_map_slam = Rz(initial_map_yaw) * T_odom_camera_initial
             * inverse(T_slam_camera_initial)
```

统一的 `T_map_slam` 用于 ROS 视觉里程计、完整历史相机轨迹、稀疏地图点，
以及计算动态 `map -> odom`；二维建图继续按这些历史位姿重投影。
轮速内部优化与局部 `odom -> base_footprint` 不变。轮速诊断位置也旋转到同一
初始 map 方向，避免用不同方向的坐标直接比较。

这是使用已知出生方向选择地图坐标，不持续读取 Gazebo 真值替代 SLAM。
当前出生平面位置固定为 `(0, 0)`；若后续支持非零出生位置，需要同时增加初始
平移对齐。核心导出的轨迹与点云仍保留原内部 SLAM 坐标，离线评估不受影响。

通用 `stereo_slam.launch.py` 的 `initial_map_yaw` 默认 0，要求有限数；非零值
要求 `align_to_odom=true`。Gazebo launch 自动与 `spawn_yaw` 保持一致。
RViz 新增 `Robot Axes (red X forward)`：红色 X 指车头、绿色 Y 指左侧。
Gazebo 透视窗口和 RViz 俯视窗口的观察角度仍可不同，应比较坐标系内的姿态。

## 验证

- 增强的 ROS 节点回归在旧安装版本上复现缺失的初始偏航：指定 0.5 弧度后，
  相机位置仍未旋转，断言 `initial heading did not rotate camera X` 失败。
- 新版本编译安装后，在两个独立 ROS domain 中分别验证 0 和 0.5 弧度：
  相机路径、视觉里程计、机器人 TF、合成平面稀疏点云及轮速诊断坐标均通过。
  对应保存 24 与 21 条一致性记录；无图像时刻 TF 的等待行为继续通过。
- launch 回归检查 `spawn_yaw=0 / 0.5 / -0.7` 均正确传给 `initial_map_yaw`，
  保留 Nav2 全部配置检查。安装的 launch 与 RViz 文件和源码一致。
- 沙箱网卡/UDP 提示仍存在，但上述测试实际完成 ROS 数据交换并通过断言。
- 经用户授权重新启动完整仿真，现场验收记录位于
  `ros2_runtime_logs/sim-20261113-192216-wI9zV3/diagnostics/heading_alignment.json`。
  在同一仿真时刻 26.128 秒，Gazebo 实际偏航为 28.64788976°，
  `map -> base_footprint` 偏航为 28.64859022°，误差 0.00070046°，
  平面位置误差 0.00012721 米。odom 仍从零航向开始，map 与 odom 的初始
  方向差由动态 TF 正确表达。地图已有 16 个占据栅格，轨迹已有 85 帧。
- 同次运行的 `nav_plan_acceptance.json` 确认 Nav2 规划成功，生成并发布
  25 点路径；全局代价地图为 240×240，局部代价地图为 60×60，均有有效数据。
  仅请求规划，未下发机器人运动；本次验证覆盖初始姿态，不代表长距离漂移评估。
- 最初实时采样曾遇到自动审批服务连接故障；后续授权重试后上述实测成功。
  保存旧二维地图时，旧仿真已于 19:17 正常关闭，`/map` 无发布者，保存超时。
  旧输出仍保留 3953 帧轨迹、310 个关键帧及 4378 个稀疏地图点，未被覆盖。
- 新仿真的初始验收地图已通过 `map_saver_cli` 保存到本次运行目录的
  `maps/initial_heading_verified.yaml` 与 `.pgm`，尺寸 240×240、分辨率 0.05 米。
  该地图只覆盖初始化时看到的区域，不能替代旧运行的完整二维地图。

复现（ch13 目录，已 source ROS 与工作区）：

```bash
ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 python3 -s test/test_wheel_fusion_ros.py --initial-map-yaw 0
ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1 python3 -s test/test_wheel_fusion_ros.py --initial-map-yaw 0.5
```

已有地图需要保存后结束旧 launch，再启动新版本重新建图。只重启 RViz 无法
改变仍在运行的旧 SLAM 节点初始化方向。
