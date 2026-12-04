# 双目视觉惯性 SLAM 与室内导航

唐健刚的个人项目，基于《视觉 SLAM 十四讲》第二版 ch13。用双目和 IMU 实现 Gazebo 室内建图与 Nav2 导航，用 EuRoC 对照 VINS-Fusion、ORB-SLAM3 和不同的稠密建图深度来源。

[项目成果 PDF](assets/project-results.pdf) · [稠密建图对照 CSV](assets/comparison.csv) · [ch13 使用与排查指南](ch13/README.md)

![EuRoC 同视角下的原版 SGBM、边缘一致性过滤与 Fast-FoundationStereo 点云](assets/dense-comparison.png)

在 EuRoC `V1_01_easy` 上固定 256 对图像、ORB-SLAM3 双目＋IMU 轨迹和融合参数。相比 SGBM，Fast-FoundationStereo 将点云 P95 误差从 26.45 cm 降至 13.09 cm，固定区域覆盖率从 90.23% 提升至 96.42%。模型在 CPU 上平均推理 4.19 秒/对，这组结果用于离线建图。

## 从源码安装

目标环境为 **Ubuntu 22.04 amd64、ROS 2 Humble、Gazebo Harmonic（gz-sim 8）**。先按 [ROS 2 Humble Ubuntu 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 配置 ROS 软件源并安装 `ros-humble-desktop`。再按 [Gazebo Harmonic 安装指南](https://gazebosim.org/docs/harmonic/install_ubuntu/) 配置 OSRF 软件源。Humble 与 Harmonic 使用 `ros-humble-ros-gzharmonic` 的桥接包。 [Gazebo 和 ROS 的版本说明](https://gazebosim.org/docs/harmonic/ros_installation/)

安装系统依赖：

```bash
sudo apt update
sudo apt install build-essential cmake curl patch git \
  libeigen3-dev libopencv-dev libceres-dev libsuitesparse-dev \
  libboost-filesystem-dev libboost-system-dev libboost-program-options-dev \
  libboost-serialization-dev libgoogle-glog-dev libgflags-dev libgtest-dev \
  libgl1-mesa-dev libglu1-mesa-dev libglew-dev freeglut3-dev libx11-dev \
  python3-colcon-common-extensions python3-opencv python3-numpy python3-scipy \
  python3-matplotlib python3-yaml python3-psutil python3-venv \
  ros-humble-ament-cmake ros-humble-cv-bridge ros-humble-libg2o ros-humble-sophus \
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-teleop-twist-keyboard \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  gz-harmonic ros-humble-ros-gzharmonic python3-gz-transport13 python3-gz-msgs10 \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly
```

在仓库根目录运行：

```bash
bash setup.sh          # 默认编译 ROS 2 节点、VINS-Fusion 和深度建图
# bash setup.sh --orb  # 需要 ORB-SLAM3 及其 ROS 2 适配时使用
```

`setup.sh` 下载固定版本的依赖，在当前目录的 `3rdparty/` 下构建。编译安装结果位于 `ch13/ros2_install/`。EuRoC 数据和模型权重按下面的复现步骤获取。

## 启动 Gazebo 和 Nav2

以下命令在 `ch13` 下执行：

```bash
cd ch13
./start_sim.sh --check
./run.sh sim
```

在另一个终端进入 `ch13`。等待 SLAM 跟踪状态进入 `1` 后，可执行 `./run.sh teleop` 键盘控制。地图发布后在 RViz 用 **Nav2 Goal** 选目标。需要只建图时用 `./run.sh sim --mapping --dense`；在地图还发布时用 `./run.sh save-map` 保存二维地图。也可在 `ch13` 运行 `./run.sh sim --map maps/stereo_lab_20261118_181004.yaml` 加载包内示例地图。

## 复现 EuRoC 和 CPU 深度对照

1. 从 [ETH Zurich EuRoC](https://doi.org/10.3929/ethz-b-000690084) 下载 ASL 格式的 Vicon Room 1 数据。将序列解压为 `ch13/V1_01_easy/mav0/` 等目录。稠密误差对照需要序列中的 `mav0/pointcloud0/` 参考扫描。
2. 使用 `bash setup.sh --orb` 安装 ORB 依赖后，在 `ch13` 跑完整序列。该命令输出轨迹和建图输入帧。

   ```bash
   ./run_euroc_suite.sh orb V1_01_easy --sensor-mode imu --compare-depth --headless
   ```

3. 准备 ONNX Runtime 和官方动态尺寸的权重。在 Ubuntu 22.04 的 `ch13` 目录运行：

   ```bash
   /usr/bin/python3 -m venv --system-site-packages .venv
   source .venv/bin/activate
   python -m pip install 'numpy<2' 'onnxruntime>=1.17,<2'
   mkdir -p results/depth-model/models
   curl -fL --retry 3 --retry-all-errors \
     https://huggingface.co/nvidia/c-fast-foundationstereo/resolve/main/onnx/c_fast_foundationstereo_bp2_dynbatch_dynhw.onnx \
     -o results/depth-model/models/c_fast_foundationstereo_bp2_dynbatch_dynhw.onnx
   ./run_depth_model.sh prepare
   ```

4. 准备命令会打印图像包目录。在同一终端把该路径传给推理和对照命令：

   ```bash
   ./run_depth_model.sh infer '准备步骤打印的图像包路径'
   ./run_depth_model.sh compare '准备步骤打印的图像包路径'
   ```

对照报告的路径会在终端打印。预演时可以在 `prepare` 后加 `--max-pairs 12`。完整结果包含三份 PLY、同尺度俯视图和误差 CSV。

## 关键实现

- [历史观测缓存](ch13/include/myslam/occupancy_history.h)与[逐格一致性测试](ch13/test/test_occupancy_history.cpp)。2,000 帧合成基准中，追加一帧的栅格重建阶段由 313.81 ms 降至 0.92 ms。
- [ORB-SLAM3 逐帧诊断](ch13/tools/euroc/orb_diagnostics.py)及 [EuRoC 评测入口](ch13/tools/euroc_suite.py)。
- [深度模型对照](ch13/tools/depth_model_compare.py)及 [ONNX Runtime 推理入口](ch13/tools/euroc/infer_fast_foundation.py)。

[上游 slambook2](https://github.com/gaoxiang12/slambook2) 的版权声明见 [LICENSE](LICENSE)。VINS-Fusion 和 ORB-SLAM3 的兼容改动遵循各自的上游许可，见 [VINS-Fusion 许可证](setup/VINS-Fusion-LICENCE) 和 [ORB-SLAM3 许可证](setup/ORB-SLAM3-LICENSE)。EuRoC 数据来自 ETH Zurich，模型来自 [NVIDIA Fast-FoundationStereo](https://github.com/NVlabs/Fast-FoundationStereo)。
