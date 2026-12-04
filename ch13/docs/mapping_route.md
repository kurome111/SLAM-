# Gazebo 指定路线建图

在 `ch13` 目录运行。自动模式默认启动 Gazebo 服务端、VINS-Fusion、建图节点和 RViz。Gazebo 界面可选，路线跟踪使用 Gazebo 的仿真位姿，建图仍使用双目深度和 VINS-Fusion 估计的位姿。

```bash
./run_mapping_route.sh                            # 自动跑完整路线，在 RViz 看建图
./run_mapping_route.sh --gazebo-gui                # 同时查看 Gazebo 机器人运动
./run_mapping_route.sh --limit 2 --no-rviz          # 只跑前两个航点，检查启动和保存
./run_mapping_route.sh --manual                    # 原有键盘控制建图流程
./run_mapping_route.sh --check                     # 只检查路线和静态障碍间距
```

默认路线先绕障碍物 A 重访初始视角，再沿外围观察四面墙，并从不同方向观察其余障碍物。到达观察航点后，机器人调整朝向，等双目深度与 SLAM 位姿配对后再出发。是否检测到视觉回环，由现有 SLAM 模块判断。仿真降速会让实际等待时间变长。

如需自定义路线，复制 `config/stereo_lab_mapping_route.json`，修改航点后先用 `--check` 检查。

```bash
./run_mapping_route.sh --route config/my_route.json --check
./run_mapping_route.sh --route config/my_route.json --speed 0.18
```

- `x`、`y` 使用 Gazebo 世界坐标，单位为米。相邻航点间按直线行驶，绕障时添加中间航点。
- 观察航点使用 `look_at: [x, y]` 指定相机朝向的目标位置，或者使用 `yaw_deg` 指定车头航向角。角度以世界 `+X` 为零，逆时针为正。
- 只需经过的航点可以设置 `"observe": false`。路线检查使用 `stereo_lab` 的静态碰撞几何。
- `--speed` 的单位是 m/s，默认 `0.20`。`--turn` 的单位是 rad/s，默认 `0.40`。

每次自动运行会创建 `results/mapping-route/<本次运行>/`，也可通过 `--output` 指定结果根目录。走完路线后会退出。中途按一次 `Ctrl+C`，等待程序保存二维地图和稠密点云并打印路径。

| 文件 | 用途 |
|---|---|
| `map.yaml`、`map.pgm` | 二维占据地图，加载时使用 YAML |
| `output/dense_map.ply` | 本次生成的稠密点云，可用 MeshLab 打开 |
| `waypoints.csv` | 到点时的仿真时间、机器人位置、朝向和新配对的深度帧数 |
| `route.json` | 运行时采用的路线配置 |
| `console.log`、`map_saver.log` | 仿真与建图日志，以及二维地图保存日志 |
| `status.json` | 运行状态和点云路径 |

手动模式的输出由原脚本管理，以终端打印的结果目录为准。
