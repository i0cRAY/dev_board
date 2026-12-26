#!/bin/bash
# 在 rescue-px4 容器裡執行，由 start.sh 啟動。用法：container.sh <開發板的 IP> <開發板收 MAVLink 的 port>
set -e
root="$(cd "$(dirname "$0")/.." && pwd)"
bin=/opt/px4/build/px4_sitl_default/bin
trap 'kill $(jobs -p) 2>/dev/null' EXIT
trap exit INT TERM

cd /opt/px4
"$bin/px4" -d &
px4=$!
# 開機腳本跑到最後才開 logger，等它起來再下指令。PX4 還沒準備好時 px4-* 指令會一直等，所以加 timeout
ready() { timeout 2 "$bin/px4-logger" status > /dev/null 2>&1; }
for _ in $(seq 30); do
  kill -0 $px4 2>/dev/null || { echo "PX4 沒有啟動成功" >&2; exit 1; }
  ready && break
  sleep 1
done
ready || { echo "等了 30 秒以上 PX4 還沒開機完成，看上面 Gazebo 有沒有當掉" >&2; exit 1; }

"$bin/px4-param" set NAV_DLL_ACT 0  # 沒有接地面站也能飛（Gazebo 組的 README）
# 給開發板的 onboard instance（spec §4）
"$bin/px4-mavlink" start -u 14581 -o "$2" -t "$1" -m onboard -r 4000000
"$root/build/bridge/bridge" "$root/config/dev_board.json" &
echo "PX4、Gazebo、橋接程式都開好了；MAVLink 送到 $1:$2"
wait -n
