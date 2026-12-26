#!/bin/bash
# 一次開好 PX4 SITL、Gazebo 和橋接程式，並讓 PX4 多送一份 MAVLink 給開發板（M3 01、spec §4）。
# 從任何地方都能執行，要先建好 rescue-px4（docker build -t rescue-px4 sim）、編好橋接程式（README「橋接程式」一節）
# 用法：sim/start.sh [場景，預設 rescue_lesson3] [開發板的 IP，預設 127.0.0.1]
# Ctrl-C 結束，PX4 和 Gazebo 跟著容器一起關掉。飛行用 sim/fly.sh，容器名稱是 rescue-px4
set -e
root="$(cd "$(dirname "$0")/.." && pwd)"
world="${1:-rescue_lesson3}"
board="${2:-127.0.0.1}"
mavlink_port="$(sed -nE 's/.*"mavlink_port": *([0-9]+).*/\1/p' "$root/config/dev_board.json")"
[ -x "$root/build/bridge/bridge" ] || { echo "build/bridge/bridge 還沒編（README「橋接程式」一節）" >&2; exit 1; }
[ -n "$mavlink_port" ] || { echo "config/dev_board.json 找不到 mavlink_port" >&2; exit 1; }

mkdir -p "$HOME/.cache/rescue-gz/fuel"  # 走動的人的模型只下載一次
tty=(); [ -t 0 ] && tty=(-t)
# --network host：開發板程式在主機上，兩邊都用 127.0.0.1。GZ_IP 讓 Gazebo 的 topic 不要送到區網
# Gazebo 組用 ogre，但它要有 X 視窗，在容器裡會當掉，所以用 ogre2。PX4 的開機腳本把這個變數原樣接在 --render-engine 後面，
# 不開視窗的選項只能一起放在這裡
exec docker run --rm --init -i "${tty[@]}" --name rescue-px4 --network host \
  --device /dev/dri --group-add "$(getent group render | cut -d: -f3)" --group-add "$(getent group video | cut -d: -f3)" \
  -e GZ_IP=127.0.0.1 -e GZ_PARTITION=rescue-px4 -e HEADLESS=1 \
  -e PX4_SYS_AUTOSTART=4001 -e PX4_SIM_MODEL=gz_x500_rescue -e PX4_GZ_WORLD="$world" \
  -e PX4_GZ_SIM_RENDER_ENGINE="ogre2 --headless-rendering" \
  -v "$HOME/.cache/rescue-gz/fuel:/root/.gz/fuel" -v "$root:$root:ro" \
  rescue-px4 bash "$root/sim/container.sh" "$board" "$mavlink_port"
