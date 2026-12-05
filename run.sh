#!/usr/bin/env bash
# 启动 photonvision+：只起 server，由它拉起 core / slam（见 docs/architecture/60-engineering.md §6）。
# 用法：./run.sh [--port 8080] [--listen 0.0.0.0] [--zenoh-connect tcp/HOST:7447] [--no-spawn] [额外 server 参数...]
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$root"
server="$root/execute/photonvision_server"
if [[ ! -x "$server" ]]; then
    echo "找不到 $server；先构建：cmake --build build" >&2
    exit 1
fi

# execute/ 里只有可执行文件，运行期 .so 在 vcpkg / zenoh 的 lib 目录
lib_dirs=(
    "$root/vcpkg_installed/x64-linux/lib"
    "${PV_ZENOH_ROOT:-/usr/local}/lib"
)
export LD_LIBRARY_PATH="$(IFS=:; echo "${lib_dirs[*]}")${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

exec "$server" \
    --config "$root/config/photonvision.yaml" \
    --web-root "$root/web" \
    "$@"
