# 诊断指标说明

诊断只读取中间状态，不修改原始官方源码、残差权重或优化变量。
兼容副本中的插入代码保存在构建目录 `vins_adapter/upstream/ros2_compatibility.patch`。
普通仿真与统一离线入口设置 `CH13_DIAGNOSTICS_DIR` 后启用 CSV 记录。

## 逐帧文件

| 文件 | 主要字段 | 含义和限制 |
|---|---|---|
| frontend.csv | left_features、right_features | 光流和筛选后输出的特征数量，不是真值内点数量 |
| frontend.csv | retention_ratio | 上一帧输出 ID 在当前帧的留存比例，含空间筛选的影响 |
| frontend.csv | stereo_ratio | 输出右目 ID 数／左目 ID 数，不能当作正确匹配率 |
| frontend.csv | grid_8x6_coverage | 左目特征覆盖的网格数／48 |
| frontend.csv | lk_valid_before_fb、fb_valid | 前向 LK 成功数、回程检查后数量；未做回程检查时记 -1 |
| frontend.csv | fb_error_p50_px、fb_error_p95_px | 前向和回程均成功的候选点回程距离，包含超过 0.5 px 后被拒绝的点 |
| frontend.csv | tracking_ms | 当前图像光流、补点、双目关联等实际处理耗时 |
| frontend.csv | callback_to_tracking_start_ms | 仿真左图到达回调到开始跟踪的内部等待，不含相机到 DDS 的传输；离线未记录时为 NaN |
| stereo_sync.csv | stereo_skew_s、dropped_left、dropped_right | ROS 双目同步时间差与同步器拒绝事件，离线精确配对不生成该文件 |
| imu_input.csv | dt_s、两个范数 | 实际送入估计器的 IMU 时间间隔、加速度和角速度范数 |
| backend.csv | solver_iterations、termination_type、solver_ms | Ceres 实际迭代、终止枚举和求解时间；0=收敛，1=未收敛，2=失败，3=用户成功，4=用户失败 |
| backend.csv | initial_cost、final_cost | 同一次窗口求解前后的 Ceres 鲁棒代价，窗口大小或权重不同不能横向直接比较 |
| backend.csv | visual_whitened_norm_p50/p95 | 各二维视觉因子在解处的白化残差范数，不再施加鲁棒核；不是像素误差 |
| backend.csv | imu_whitened_norm_p50 | 各十五维 IMU 因子的白化残差范数，不是独立 NIS 或 NEES 检验 |
| backend.csv | latest_imu_*_residual_* | 最新窗口间隔的原始预积分残差；旋转使用原代码的二倍四元数向量小角度形式 |
| backend.csv | ba_x/y/z、bg_x/y/z | 最新窗口状态的零偏估计，单位分别 m/s²、rad/s；没有附上零偏真值，不能据此判断准确度 |
| backend.csv | diagnostic_ms | 额外统计的耗时，便于判断记录开销 |
| geometry.csv | evaluated_tracks、rejected_tracks | 原有外点检查实际评估的轨迹数量和拒绝数量；它不是独立 PnP/RANSAC 几何内点率 |
| geometry.csv | positive_depth_tracks、candidate_tracks | 上述候选轨迹中深度为正的数量，不等于深度误差小 |
| geometry.csv | mean_track_reprojection_p50/p95_normalized | 原有检查先对每条轨迹的重投影距离取平均，再对轨迹取分位数；归一化图像坐标，不是像素 |
| trajectory_error_raw/loop.csv | ATE、1 s RPE | 有数据集真值时生成；RPE 时间为向前 1 秒区间的起点，不跨越大于 0.35 秒的输出空缺 |
| depth.csv | accepted、consistency_rejected、uncertainty_rejected、odom_tf | 仿真现有深度诊断话题，记录接受／拒绝计数和图像时刻里程计变换是否可用；不代表深度真值准确度 |
| mapping.csv | waiting_for_pose、missing_poses、rebuild_ms、archive_bytes | 仿真现有建图诊断话题，分别表示等待、关联缺失、重构耗时和归档大小；时间戳取回调时的 ROS 仿真时钟 |

`resources.csv` 由外层入口记录各子进程 CPU 和 RSS。RSS 含共享页，不应直接把各进程 RSS 相加当作物理独占内存。
离线同步回放为了保证数据不丢帧，可以慢于真实时间；它的处理耗时不代表实时系统的排队和帧率。
输入 CSV 的 50 ms 时间间隔只说明相机采集频率，不说明程序能实时跑到 20 FPS。

## 自动报告

`report.html` 汇总精度和诊断曲线，曲线按同一组传感器时间戳绘制。
`diagnostics_summary.csv` 给出实际记录值的均值、中位数、P95、最大值和样本数。
`anomaly_candidates.csv` 按回程误差、视觉残差和求解耗时列出高值时间戳；
这些是回放排查入口，不是根因判定。静止、转弯、光照变化都可能造成合理变化。
视觉和 IMU 的白化残差具有不同维度，图中分位数也不同，应关注各自随时间的变化，不能直接比较曲线幅值。

缺失的指标写入 `diagnostics_summary.json` 的 `not_recorded`，不补零、不伪造协方差。
当前没有实现状态协方差恢复、NEES、独立零偏真值误差、回环精确率、稠密地图墙厚度测量和绝对端到端传感延迟。
这些指标需要可靠真值、独立标签或额外记录接口，应作为后续实验增加。

## 对照实验顺序

1. 固定序列、参数、代码版本、硬件和输出采集策略，记录 manifest。
2. 先看原始 VIO 的 RPE，定位误差开始变大的时间；再看回环后的 ATE。
3. 同步查看该片段的图像、特征质量、视觉残差、惯性残差、零偏和耗时。
4. 一次改变一个条件，如时间偏移、位姿预测、已知零偏或建图用位姿。
5. 重复运行，比较波动；改动有效后再处理完整三组数据。

为了保留基线可追溯性，原先简历和报告引用的 `verified/` 不会被本次新实验覆盖。
