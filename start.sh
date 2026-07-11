#!/bin/bash
# 立体相机 Web 控制系统一键启动脚本
# 用法: ./start.sh [--output-dir <dir>] [--fps <n>]

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
OUTPUT_DIR="/home/sunrise/record_data"
FPS=30

# 解析参数
while [[ $# -gt 0 ]]; do
    case "$1" in
        --output-dir) OUTPUT_DIR="$2"; shift 2 ;;
        --fps)        FPS="$2";        shift 2 ;;
        *) echo "Unknown option: $1"; exit 1 ;;
    esac
done

BINARY="$SCRIPT_DIR/build/stereo_recorder"
WEBSERVER="$SCRIPT_DIR/web_server.py"

if [[ ! -x "$BINARY" ]]; then
    echo "[start.sh] 未找到可执行文件，正在编译..."
    mkdir -p "$SCRIPT_DIR/build"
    cd "$SCRIPT_DIR/build"
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=OFF
    make -j4
    cd "$SCRIPT_DIR"
fi

mkdir -p "$OUTPUT_DIR"

# 清理上次残留的 socket 和 shm
rm -f /tmp/stereo_ctrl.sock
rm -f /dev/shm/stereo_preview

# 捕获 Ctrl+C，优雅退出
cleanup() {
    echo ""
    echo "[start.sh] 正在停止..."
    kill "$CPP_PID" 2>/dev/null || true
    kill "$PY_PID"  2>/dev/null || true
    wait "$CPP_PID" 2>/dev/null || true
    wait "$PY_PID"  2>/dev/null || true
    echo "[start.sh] 已退出"
}
trap cleanup SIGINT SIGTERM

echo "[start.sh] 输出目录: $OUTPUT_DIR"
echo "[start.sh] 传感器帧率: ${FPS}fps"
echo ""

# 启动 C++ 采集程序（需要 sudo）
echo "[start.sh] 启动 stereo_recorder..."
sudo "$BINARY" --output-dir "$OUTPUT_DIR" --fps "$FPS" &
CPP_PID=$!

# 等待 Unix socket 就绪（最多 10 秒）
echo "[start.sh] 等待相机初始化..."
for i in $(seq 1 20); do
    sleep 0.5
    if [[ -S /tmp/stereo_ctrl.sock ]]; then
        echo "[start.sh] 相机就绪"
        break
    fi
    if ! kill -0 "$CPP_PID" 2>/dev/null; then
        echo "[start.sh] ERROR: stereo_recorder 已退出，请检查相机连接"
        exit 1
    fi
done

# 启动 Python Web 服务
echo "[start.sh] 启动 web_server.py..."
python3 "$WEBSERVER" &
PY_PID=$!

# 获取本机 IP
IP=$(hostname -I | awk '{print $1}')
echo ""
echo "============================================"
echo "  Web 控制台: http://${IP}:8080"
echo "  按 Ctrl+C 停止"
echo "============================================"
echo ""

# 等待两个进程
wait "$CPP_PID" "$PY_PID"
