# ch13 代码检查与修复（2026-11-12）

本轮检查从 `gazebo_nav2.launch.py` 出发，覆盖 ROS 启动、Nav2 参数、在线
SLAM、轨迹记录与历史栅格重建。已修改源码并编译安装到 `ros2_install`。

## 已修复的问题

| 问题 | 原行为及影响 | 修改 |
| --- | --- | --- |
| Nav2 高度范围不一致 | 体素层 0.05 × 16，只覆盖 0.8 米；输入障碍允许到 1.4 米，高处点会超出体素范围 | 体素高度改为 0.10 × 16，覆盖 1.6 米；层和观测源上限统一为 1.4 米 |
| 清障来源缺少地面 | 同一个障碍点云既标记又清障，地面被过滤后，缺少原障碍消失后的清障射线 | 障碍点仅标记；可靠深度点（含地面）独立清障，不标记地面 |
| 机器人轮廓不匹配 | 示例圆形半径 0.22 米不能完整包住车体角点及车轮组合外形 | 两张代价地图使用矩形 footprint，DWB 用 ObstacleFootprint 检查完整轮廓 |
| 纯建图仍依赖 Nav2 | `use_nav2=false` 仍导入 nav2_common，启动脚本仍强制检查 Nav2 包 | 延迟到启用导航后才解析 Nav2；纯建图仅检查实际依赖 |
| 轨迹快照与优化交错 | 前端释放 UpdateMutex 后才读取当前帧、参考关键帧的相对位姿；后台可能已经修改参考关键帧 | 在前端持锁期间捕获 TrackingResult，轨迹记录使用该快照 |
| 稀疏地图发布存在并发读取 | 发布时读取 is_outlier 和多个点的位置，可能跨越后端优化 | 持地图更新锁复制点坐标，序列化和发布在锁外完成 |
| 非法缩放可能触发 OpenCV 异常 | resize 在 image_scale 校验前执行；过小缩放还可能生成零尺寸图像 | 构造时检查有限数及范围；resize 前检查最终尺寸；参数错误明确退出 |
| 多级输出目录保存失败 | mkdir 只创建最后一级目录，父目录不存在时无法保存 | 使用递归创建目录；新增保存回归测试 |
| headless 配置仍开窗口 | euroc_headless.yaml 的 enable_viewer 为 1 | 改为 0 |

Nav2 覆盖参数集中到 `config/nav2_stereo.yaml`，启动时与 Humble 默认参数递归
合并。当前安装的 Humble RewrittenYaml 只替换已有参数，不能直接添加新的清障
观测源，因此使用显式合并并在 launch 结束时清理临时参数文件。

未改动现有 Gazebo 最大深度 20 米和敏感度门限 0.50 米；修正文档中仍写着
4 米和 0.20 米的描述。按当前相机参数，敏感度筛选后的理论距离上限约 5.3 米。

## 性能优化

OccupancyHistory 原先每处理一帧历史观测，都初始化并遍历整张投票栅格。
现复用投票缓冲，仅处理本帧射线触及的格子，保留同帧障碍优先、每格每帧最多
一票、历史顺序和原有概率门限。

合成基准：1000 帧、每帧 100 个点、240 × 240 栅格、关闭地面拟合，使用
`c++ -O3`。三轮耗时中位数从 51.70 ms 降到 34.09 ms，约减少 34%；每轮
最终栅格的校验值均为 `3989203676527628806`。这是重建函数的局部基准，
不能等同于整套 SLAM 提速，也不包含地面拟合、SGBM 和 ROS 通信成本。

## 验证结果

- ROS2 colcon 编译、安装完成；第三方 Pangolin/DBoW3 编译警告仍存在。
- 编译结束后运行 CTest：13 项全部通过。新增在线 SLAM 回归检查参考关键帧
  修正后历史非关键帧轨迹的变化、多级目录保存；新增 Nav2 参数合并和可选依赖检查。
- 实际 Nav2 controller_server 成功 configure/activate，加载 ObstacleFootprint；
  合成点云验证 0.8 米以上障碍可标记，地面清障射线可清除测试中的低障碍旧体素。
- 既有真实 ROS 建图集成测试通过：无对应位姿不建图；延迟位姿可建图；只修正
  位姿就能将历史墙体移动 5 米并移除旧位置；诊断监视器能保存 JSON。
- `start_sim.sh --check --mapping` 通过；shell 和修改后的 Python 文件语法检查通过。
- 非法 `image_scale=0` 启动检查：输出明确错误并以状态码 1 退出。
- EuRoC V1_01_easy 前 300 帧正常结束：176 帧初始化、117 帧良好跟踪、7 帧
  较弱跟踪、0 帧 LOST，124 个有效位姿、13 个关键帧，多级目录保存成功。
  输出在 `/tmp/ch13-review-euroc/nested/results/`。该短序列未触发回环，未评估 ATE/RPE。

ROS 测试环境提示网卡枚举和 UDP 权限受限，但上述节点实际完成了消息交换及
断言；没有将这些提示当作通信成功或失败的唯一依据。

## 尚未验证及现有边界

没有重跑完整 Gazebo 运动路线，因此不能宣称已解决所有漂移、伪障碍或跟踪丢失。
已有 `sim-20261112-231325-AO4ckL/output/statistics.txt` 记录 5075 帧、6 帧 LOST、
6 次确认重定位、12 次接受回环；这不能证明地图偏移只有一个原因。

历史建图仍有 `max_mapping_scans=2000` 容量上限，达到后会丢弃新观测；长路线
需要分块地图或缓存淘汰策略。EuRoC 初始化等待较长的问题也未在本轮调整门限。

本轮可复查命令：

```bash
cd ~/slambook2-master/ch13
ctest --test-dir ros2_build/myslam --output-on-failure
./start_sim.sh --check --mapping
source /opt/ros/humble/setup.bash
source ros2_install/setup.bash
ROS_DOMAIN_ID=86 ROS_LOG_DIR=/tmp/myslam-map-test python3 test/test_occupancy_mapper_ros.py
```

已有安装已更新。实际查看仿真效果可运行 `./start_sim.sh --mapping`，启用导航则
运行 `./start_sim.sh`；先结束旧仿真，等待跟踪状态进入 GOOD 后再移动。

## 23:43 截图跟进：车轮 TF 缺失

截图中只有左右车轮的 TF 报红。两个车轮均为 continuous 关节，原配置只有差速
驱动和 odom TF，没有发布其关节角度，也没有桥接 `/joint_states`。
现增加 Gazebo JointStatePublisher（50 Hz，左右车轮），以及
`gz.msgs.Model -> sensor_msgs/msg/JointState` 单向桥接，使现有
robot_state_publisher 能发布 `base_link -> left/right_wheel_link`。
参考 [Gazebo 8 官方插件说明](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointStatePublisher.html)。

Xacro 和桥接参数检查通过；13 项 CTest 全部通过。隔离的真实无界面 Gazebo
测试成功接收左右车轮 JointState，并从 robot_state_publisher 接收两个车轮 TF。
该测试不运行相机或导航，不能替代完整视觉导航路线验证。资源已重新安装，
当前已启动的 Gazebo 模型需要重启才会加载新增插件。

截图对应 `sim-20261112-234028-l9cnCz`：后续地图缓存从 1 增长到 12、占据
格子增至 240，轨迹约每 0.4 秒更新；不能根据截图认定地图卡住。静止时会按
运动门限丢弃重复观测。当前启动没有 AMCL 定位生命周期管理器，面板的
Localization inactive 不能替代 `/visual_slam/status` 来判断视觉跟踪。

同次运行的 RViz 日志另有 `active samplers with a different type refer to the
same texture image unit` 着色器错误。车轮 TF 修复不解决该图形渲染问题；
它与 `/map` 数据是否正常发布需要分开验证。本轮没有验证显卡渲染修复。
