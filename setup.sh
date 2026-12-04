#!/usr/bin/env bash
set -eo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
third="$root/3rdparty"
cache="${CH13_DOWNLOAD_CACHE:-$third/.archives}"
jobs="${CH13_JOBS:-2}"
with_orb=false
case "${1:-}" in
    '') ;;
    --orb) with_orb=true ;;
    --help|-h)
        printf '%s\n' '用法：./setup.sh [--orb]' \
            '下载固定版本的依赖并编译 ch13。--orb 额外编译 ORB-SLAM3 和 ROS 2 适配节点。' \
            'CH13_JOBS 可设置第三方依赖编译并行数，默认为 2。'
        exit 0 ;;
    *) printf '无法识别的参数：%s\n' "$1" >&2; exit 2 ;;
esac
if (( $# > 1 )) || [[ ! "$jobs" =~ ^[1-9][0-9]*$ ]]; then
    printf '请参考 ./setup.sh --help。\n' >&2
    exit 2
fi
[[ -r /opt/ros/humble/setup.bash ]] || {
    printf '请先按 README 安装 ROS 2 Humble 和系统依赖。\n' >&2; exit 1;
}
source /opt/ros/humble/setup.bash
for tool in curl tar cmake c++ git python3 colcon patch sha256sum; do
    command -v "$tool" >/dev/null || {
        printf '缺少 %s，请先安装 README 中的系统依赖。\n' "$tool" >&2; exit 1;
    }
done
mkdir -p "$third/DBoW3" "$third/Pangolin" "$cache"
scratch="$(mktemp -d "$third/.setup-XXXXXXXX")"
trap 'rm -rf -- "$scratch"' EXIT

fetch() {
    local repo="$1" revision="$2" target="$3" archive_name="$4"
    local archive="$cache/$archive_name.tar.gz" staging
    if [[ -f "$target/.ch13-revision" ]] && [[ "$(cat "$target/.ch13-revision")" == "$revision" ]]; then
        return
    fi
    if [[ -e "$target" || -L "$target" ]]; then
        printf '已有其他来源的目录：%s。请使用新解压的源码目录运行安装。\n' "$target" >&2
        exit 1
    fi
    staging="$(mktemp -d "$scratch/source-XXXXXXXX")"
    if [[ ! -s "$archive" ]]; then
        curl --fail --location --show-error --silent --retry 3 --retry-all-errors \
            --connect-timeout 15 --max-time 300 \
            "https://codeload.github.com/$repo/tar.gz/$revision" -o "$staging/archive.tar.gz"
        tar -tzf "$staging/archive.tar.gz" >/dev/null
        mv -- "$staging/archive.tar.gz" "$archive"
    fi
    tar -xzf "$archive" --strip-components=1 -C "$staging"
    if [[ "$archive_name" == vins ]]; then
        python3 - "$staging/UPSTREAM_ARCHIVE.json" "$revision" "$(sha256sum "$archive" | cut -d' ' -f1)" <<'PY'
import json
from pathlib import Path
import sys

Path(sys.argv[1]).write_text(json.dumps({
    "source": "https://github.com/HKUST-Aerial-Robotics/VINS-Fusion",
    "revision": sys.argv[2],
    "archive_sha256": sys.argv[3],
    "license": "GPL-3.0",
    "upstream_files_modified": False
}, indent=2) + "\n")
PY
    fi
    printf '%s\n' "$revision" > "$staging/.ch13-revision"
    mv -T -- "$staging" "$target"
}

fetch_orb() {
    local revision=4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4
    local target="$third/ORB_SLAM3" staging="$scratch/orb"
    if [[ -f "$target/.ch13-revision" ]] && [[ "$(cat "$target/.ch13-revision")" == "$revision" ]]; then
        return
    fi
    if [[ -e "$target" || -L "$target" ]]; then
        printf '已有其他来源的目录：%s。请使用新解压的源码目录运行安装。\n' "$target" >&2
        exit 1
    fi
    git init --quiet "$staging"
    git -C "$staging" remote add origin https://github.com/UZ-SLAMLab/ORB_SLAM3.git
    git -C "$staging" config remote.origin.promisor true
    git -C "$staging" config remote.origin.partialclonefilter blob:none
    git -C "$staging" config http.version HTTP/1.1
    git -C "$staging" fetch --depth 1 --filter=blob:none origin "$revision"
    printf '%s\n' '/*' '!/*/' '/include/' '/src/' '/Thirdparty/' '/cmake_modules/' \
        '/Examples/**/*.cc' '/Examples/**/*.yaml' '/Examples_old/**/*.cc' '/Examples_old/**/*.yaml' \
        '/Vocabulary/ORBvoc.txt.tar.gz' | git -C "$staging" sparse-checkout set --no-cone --stdin
    git -C "$staging" checkout --detach --quiet "$revision"
    test -s "$staging/Vocabulary/ORBvoc.txt.tar.gz"
    patch --batch --directory="$staging" -p1 < "$root/setup/CH13_ADAPTATION.patch"
    cp -- "$root/setup/CH13_ADAPTATION.patch" "$staging/"
    printf '{"repository":"https://github.com/UZ-SLAMLab/ORB_SLAM3","revision":"%s"}\n' \
        "$revision" > "$staging/CH13_UPSTREAM.json"
    printf '%s\n' "$revision" > "$staging/.ch13-revision"
    mv -T -- "$staging" "$target"
}

fetch stevenlovegrove/Pangolin v0.5 "$third/Pangolin/source" pangolin
fetch rmsalinas/DBow3 1cc587bbfc08c0adb0ea2d00d81ad6cd4103ce39 "$third/DBoW3/DBow3-master" dbow3
fetch HKUST-Aerial-Robotics/VINS-Fusion be55a937a57436548ddfb1bd324bc1e9a9e828e0 "$third/VINS-Fusion" vins

pangolin="$third/Pangolin"
cmake -S "$pangolin/source" -B "$pangolin/build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$pangolin/install" -DBUILD_SHARED_LIBS=ON \
    -DBUILD_PANGOLIN_VIDEO=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_TESTS=OFF
cmake --build "$pangolin/build" --parallel "$jobs"
cmake --install "$pangolin/build"

dbow="$third/DBoW3"
cmake -S "$dbow/DBow3-master" -B "$dbow/build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$dbow/install" -DBUILD_SHARED_LIBS=ON -DBUILD_UTILS=OFF
cmake --build "$dbow/build" --parallel "$jobs"
cmake --install "$dbow/build"
test -s "$dbow/DBow3-master/orbvoc.dbow3"

cd "$root/ch13"
chmod +x run.sh run_depth_model.sh run_euroc.sh run_euroc_suite.sh \
    run_mapping_route.sh run_mapping_route_orb.sh start_sim.sh
./run.sh build
if "$with_orb"; then
    fetch_orb
    ./run.sh orb-build --jobs "$jobs"
    ./run_mapping_route_orb.sh --build
fi
printf '%s\n' '安装完成。可在 ch13 运行 ./start_sim.sh --check 或 ./run.sh sim。'
