#!/usr/bin/env bash
# One entry point for the existing Humble + Harmonic simulation launch.
set -eo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -z "${CH13_RUN_DIR:-}" ]]; then
    case " ${*} " in
        *' --teleop '*|*' --status '*|*' --diagnose '*|*' --help '*|*' -h '*) ;;
        *) exec "$project_dir/run.sh" sim "$@" ;;
    esac
fi
use_nav2=true
use_rviz=true
software_rendering=false
dense=false
build=false
check=false
teleop=false
status=false
diagnose=false
open_tools=true
slam_backend=vins_fusion
map_yaml=""
depth_mode=""

usage() {
    cat <<'HELP'
用法：./start_sim.sh [选项]
默认启动：Gazebo Harmonic + 机器人 + 双目 SLAM + 二维建图 + Nav2 + RViz2。
默认估计器：官方 VINS-Fusion（双目 + IMU + 官方回环）。

  --map YAML  加载已保存的二维地图并定位导航
  --mapping   只建图，关闭 Nav2（保留 Gazebo 和 RViz）
  --dense     正常退出时额外保存全局三维点云
  --depth-mode legacy|edge_consistency  覆盖 config/mapping_depth.yaml 中的建图深度模式
  --no-rviz   关闭 RViz（Gazebo 图形窗口仍会打开）
  --software-rendering  用 X11 和软件 OpenGL 启动 Gazebo/RViz，适用于虚拟机黑屏
  --no-tools  不自动打开键盘控制和建图诊断终端
  --myslam    使用原 ch13 双目与轮速方案作对照
  --build     启动前重新编译安装；未编译过时也会自动编译
  --output DIR 将本次结果存到指定根目录下的独立子目录
  --check     检查依赖和 launch 参数，不启动仿真、不自动编译
  --teleop    在当前终端运行低速键盘控制，不重复启动仿真
  --status    在当前终端持续显示 SLAM 状态，不重复启动仿真
  --diagnose  查看当前运行的跟踪、优化、地图重构和深度诊断
  -h, --help  显示帮助

示例：./start_sim.sh --build   # 更新并启动全部仿真导航功能
      ./start_sim.sh --check
      ./start_sim.sh --teleop   # 在另一个终端执行
主启动终端按 Ctrl+C 正常停止整套 launch。脚本不会自动下发运动目标。
HELP
}

die() { printf '错误：%s\n' "$*" >&2; exit 1; }
while (( $# )); do
    case "$1" in
        --map)
            (( $# >= 2 )) || die '--map 需要地图 YAML 路径。'
            [[ -r "$2" && -f "$2" ]] || die "地图文件不可读：$2"
            map_yaml="$(realpath -- "$2")"
            shift ;;
        --depth-mode)
            (( $# >= 2 )) || die '--depth-mode 需要 legacy 或 edge_consistency。'
            case "$2" in
                legacy|edge_consistency) depth_mode="$2" ;;
                *) die '--depth-mode 需要 legacy 或 edge_consistency。' ;;
            esac
            shift ;;
        --mapping) use_nav2=false ;;
        --dense) dense=true ;;
        --no-rviz) use_rviz=false ;;
        --software-rendering) software_rendering=true ;;
        --no-tools) open_tools=false ;;
        --myslam) slam_backend=myslam ;;
        --build) build=true ;;
        --check) check=true ;;
        --teleop) teleop=true ;;
        --status) status=true ;;
        --diagnose) diagnose=true ;;
        -h|--help) usage; exit 0 ;;
        *) die "未知参数：$1；请使用 --help 查看用法。" ;;
    esac
    shift
done
if [[ -n "$map_yaml" ]] && { ! "$use_nav2" || [[ "$slam_backend" != vins_fusion ]] || "$teleop" || "$status" || "$diagnose"; }; then
    die '--map 请与导航启动选项一起使用。'
fi
if { "$teleop" || "$status" || "$diagnose"; } && { "$build" || "$check" || "$dense" || "$software_rendering" || ! "$use_nav2" || ! "$use_rviz" || ! "$open_tools" || { "$teleop" && "$status"; } || { "$teleop" && "$diagnose"; } || { "$status" && "$diagnose"; }; }; then
    die '--teleop/--status/--diagnose 请单独使用。'
fi
if [[ "$depth_mode" == edge_consistency && -n "$map_yaml" ]]; then
    die '--depth-mode edge_consistency 需要在线建图，请移除 --map。'
fi
if [[ "$depth_mode" == edge_consistency ]] && { "$teleop" || "$status" || "$diagnose"; }; then
    die '--depth-mode 仅用于启动在线建图。'
fi
if "$dense" && [[ -n "$map_yaml" ]]; then
    die '--dense 需要在线建图模式，请移除 --map。'
fi
if "$check" && "$build"; then
    die '--check 不执行编译，请与 --build 分开使用。'
fi

cd -- "$project_dir"
[[ -r /opt/ros/humble/setup.bash ]] || die '未找到 /opt/ros/humble/setup.bash，请先安装 ROS2 Humble。'
source /opt/ros/humble/setup.bash
command -v ros2 >/dev/null || die '未找到 ros2 命令。'

if "$diagnose"; then
    if [[ -d "$project_dir/results/latest-simulation" ]]; then
        exec python3 "$project_dir/scripts/diagnose_mapping.py" --watch --live --run-dir "$project_dir/results/latest-simulation"
    fi
    exec python3 "$project_dir/scripts/diagnose_mapping.py" --watch --live
fi

if "$teleop"; then
    ros2 pkg prefix teleop_twist_keyboard >/dev/null 2>&1 ||
        die '缺少键盘控制包：sudo apt install ros-humble-teleop-twist-keyboard'
    printf '键盘控制：初始线速度 0.1 m/s，角速度 0.2 rad/s；按 k 停止，Ctrl+C 退出。\n'
    exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
        --ros-args -p speed:=0.1 -p turn:=0.2
fi
if "$status"; then
    printf '等待 /visual_slam/status；状态含义：0=初始化，1=跟踪良好，2=跟踪较弱，3=丢失。\n'
    while true; do
        status_value="$(timeout 3s ros2 topic echo /visual_slam/status --once 2>/dev/null |
            awk '/data:/{print $2; exit}')" || status_value=""
        if [[ -z "$status_value" ]]; then
            printf '[%s] 未收到状态（SLAM 尚未启动或节点已退出）\n' "$(date '+%H:%M:%S')"
        else
            case "$status_value" in
                0) status_name='INIT' ;;
                1) status_name='GOOD' ;;
                2) status_name='WEAK' ;;
                3) status_name='LOST' ;;
                *) status_name='UNKNOWN' ;;
            esac
            printf '[%s] SLAM status=%s (%s)\n' "$(date '+%H:%M:%S')" \
                "$status_value" "$status_name"
        fi
        sleep 0.5
    done
fi

if [[ -z "$depth_mode" ]]; then
    if [[ -n "$map_yaml" ]]; then
        depth_mode=legacy
    else
        depth_mode="$(python3 -B "$project_dir/tools/mapping_depth_config.py")"
    fi
fi

if [[ ! -r ros2_install/setup.bash ]]; then
    "$check" && die '项目尚未安装，请先运行 ./start_sim.sh --build。'
    build=true
fi
if "$build"; then
    command -v colcon >/dev/null || die '缺少 colcon：sudo apt install python3-colcon-common-extensions'
    printf '正在编译并安装 myslam…\n'
    CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 colcon --log-base ros2_log build --base-paths . \
        --build-base ros2_build --install-base ros2_install \
        --packages-select myslam --cmake-args -DCMAKE_BUILD_TYPE=Release
fi
source "$project_dir/ros2_install/setup.bash"

packages=(myslam ros_gz_sim ros_gz_bridge robot_state_publisher xacro)
"$use_nav2" && packages+=(nav2_bringup)
[[ -z "$map_yaml" ]] || packages+=(nav2_map_server nav2_amcl)
"$use_rviz" && packages+=(rviz2)
for package in "${packages[@]}"; do
    ros2 pkg prefix "$package" >/dev/null 2>&1 ||
        die "缺少 ROS 包 $package。请按 README 第 10 节安装依赖。"
done
command -v gz >/dev/null || die '未找到 gz，请安装 Gazebo Harmonic 及匹配的 ros-humble-ros-gzharmonic。'
gz_versions="$(gz sim --versions)" || die '无法查询 Gazebo Sim 版本。'
[[ "$gz_versions" =~ (^|[^0-9])8\. ]] ||
    die "需要 Gazebo Harmonic（gz-sim 8），当前版本：$gz_versions"
myslam_prefix="$(ros2 pkg prefix myslam)"
[[ "$(realpath "$myslam_prefix")" == "$(realpath "$project_dir/ros2_install/myslam")" ]] ||
    die "当前 myslam 来自其他目录：$myslam_prefix"
[[ -x "$myslam_prefix/lib/myslam/stereo_occupancy_mapper" ]] ||
    die '缺少双目深度节点，请运行 ./start_sim.sh --build。'
if [[ -z "$map_yaml" ]]; then
    executables=()
    if [[ "$slam_backend" == vins_fusion ]]; then
        executables+=(vins_fusion_node vins_loop_fusion_node vins_mapping_bridge)
        vocabulary="$myslam_prefix/share/myslam/vins_upstream/support_files/brief_k10L6.bin"
    else
        executables+=(stereo_slam_node)
        vocabulary="$myslam_prefix/share/myslam/vocabulary/orbvoc.dbow3"
    fi
    for executable in "${executables[@]}"; do
        [[ -x "$myslam_prefix/lib/myslam/$executable" ]] ||
            die "缺少可执行文件 $executable，请运行 ./start_sim.sh --build。"
    done
    [[ -r "$vocabulary" ]] || die '安装目录缺少词典，请运行 ./start_sim.sh --build。'
fi

if [[ -n "${CH13_RUN_DIR:-}" ]]; then
    run_dir="$CH13_RUN_DIR"
    mkdir -p "$run_dir"
else
    mkdir -p "$project_dir/results/simulation"
    run_dir="$(mktemp -d "$project_dir/results/simulation/sim-$(date +%Y%m%d-%H%M%S)-XXXXXX")"
fi
export ROS_LOG_DIR="$run_dir/ros"
mkdir -p "$ROS_LOG_DIR"
touch "$run_dir/console.log"
launch_args=(myslam gazebo_nav2.launch.py "use_nav2:=$use_nav2"
             "slam_backend:=$slam_backend" "mapping_depth_mode:=$depth_mode"
             "use_rviz:=$use_rviz" "output_dir:=$run_dir/output")
# ROS 2 rejects an empty CLI value; omitting map_yaml selects online mapping.
if [[ -n "$map_yaml" ]]; then
    launch_args+=("map_yaml:=$map_yaml")
fi
if "$dense"; then
    launch_args+=("dense_map_path:=$run_dir/output/dense_map.ply")
fi
if "$check"; then
    ros2 launch "${launch_args[@]}" --show-args > "$run_dir/launch-arguments.txt"
    printf '环境与 launch 参数检查通过（未启动节点、未验证在线跟踪）。\n建图深度模式：%s\n检查记录：%s\n' "$depth_mode" "$run_dir"
    exit 0
fi
[[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]] ||
    die '当前没有桌面显示环境，请在虚拟机桌面的终端运行（Gazebo 需要图形窗口）。'

if [[ -n "$map_yaml" ]]; then
    printf '加载地图：%s\n等待 RViz 显示机器人和 Nav2 就绪，再使用 Nav2 Goal。\n' "$map_yaml"
    open_tools=false
else
    printf '启动：Harmonic + 双目 SLAM + 二维建图；Nav2=%s，RViz=%s\n' "$use_nav2" "$use_rviz"
    printf '估计器：%s；建图深度模式：%s\n' "$slam_backend" "$depth_mode"
    printf '等待词典加载和状态进入 1 后再移动。键盘控制请另开终端运行：\n  %q --teleop\n' "$project_dir/start_sim.sh"
fi
printf '本次日志：%s/console.log\nSLAM 输出目录：%s/output\n' "$run_dir" "$run_dir"
if "$dense"; then
    printf '正常停止后查看稠密点云：%s/output/dense_map.ply\n' "$run_dir"
fi
printf '按 Ctrl+C 正常停止。修改源码、配置或场景后，请下次加 --build。\n' 
if "$open_tools"; then
    terminal=""
    if command -v gnome-terminal >/dev/null 2>&1; then
        terminal=gnome-terminal
    elif command -v xfce4-terminal >/dev/null 2>&1; then
        terminal=xfce4-terminal
    elif command -v konsole >/dev/null 2>&1; then
        terminal=konsole
    elif command -v x-terminal-emulator >/dev/null 2>&1; then
        terminal=x-terminal-emulator
    fi
    [[ -n "$terminal" ]] || die '找不到终端模拟器；请使用 --no-tools，然后手动运行 --teleop 和 --diagnose。'
    teleop_command="cd $(printf '%q' "$project_dir"); exec $(printf '%q' "$project_dir/start_sim.sh") --teleop"
    status_command="cd $(printf '%q' "$project_dir"); exec python3 $(printf '%q' "$project_dir/scripts/diagnose_mapping.py") --watch --live --run-dir $(printf '%q' "$run_dir")"
    case "$(basename "$terminal")" in
        gnome-terminal|xfce4-terminal|konsole)
            "$terminal" --title='myslam 键盘控制' -- bash -lc "$teleop_command" &
            "$terminal" --title='myslam 建图诊断' -- bash -lc "source /opt/ros/humble/setup.bash; $status_command" &
            ;;
        *)
            "$terminal" -e bash -lc "$teleop_command" &
            "$terminal" -e bash -lc "source /opt/ros/humble/setup.bash; $status_command" &
            ;;
    esac
    printf '已打开“键盘控制”和“建图诊断”两个终端。\n'
fi
if "$software_rendering"; then
    export QT_QPA_PLATFORM=xcb
    export LIBGL_ALWAYS_SOFTWARE=1
    printf '本次使用 X11 和软件 OpenGL 渲染。\n'
fi
# Keep the log pipe open during Ctrl+C so launch can finish graceful shutdown.
exec > >(tee -i "$run_dir/console.log") 2>&1
exec ros2 launch "${launch_args[@]}"
