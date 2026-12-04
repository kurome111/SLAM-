# Gazebo 自动路线建图对照

在 `ch13` 运行。两个入口使用同一组航点、Gazebo 双目和 IMU、路线控制器、深度建图参数与地图保存流程。

```bash
./run_mapping_route.sh --limit 8 --no-rviz       # VINS-Fusion 双目＋IMU
./run_mapping_route_orb.sh --limit 8 --no-rviz   # 官方 ORB-SLAM3 双目＋IMU
./run_mapping_route_orb.sh                       # ORB 完整路线，在 RViz 看图
```

两边的选项 `--route`、`--limit`、`--speed`、`--turn` 和 `--gazebo-gui` 含义相同。
按一次 Ctrl+C 可保存已扫描部分。路线参数见[路线建图说明](mapping_route.md)。

| 文件 | VINS-Fusion | ORB-SLAM3 |
|---|---|---|
| 结果根目录 | `results/mapping-route/` | `results/mapping-route-orb/` |
| 二维地图 | `map.yaml`、`map.pgm` | 同名 |
| 稠密点云 | `output/dense_map.ply` | 同名 |
| 左目轨迹 | `output/vins_camera_trajectory_map.txt` | `output/orb_camera_trajectory_map.txt` |
| 到点记录 | `waypoints.csv` | 同名 |

左目轨迹的时间单位是秒，位置单位是米，姿态顺序为 `qx qy qz qw`。ORB 的官方格式机体轨迹另保存在 `output/orb_body_trajectory_euroc.txt`，时间单位为纳秒。

ORB 在进入航点路线前会面向起点附近的纹理做短距离往返，等惯性初始化稳定后返回起点。这段观测也会进入 ORB 的地图。两次实时仿真经过相同航点，图像采样、停留时间和实际轨迹可能有差异。这个入口适合比较地图形状、跟踪稳定性和运行耗时。同一段传感器数据上的定量轨迹比较可以继续用 README 的 EuRoC 离线流程。

重新编译 ROS 2 适配节点时运行 `./run_mapping_route_orb.sh --build`。如果官方库或词典缺失，先运行 `./run.sh orb-build`。
