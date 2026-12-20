#!/usr/bin/env python3
"""展示用：從跑著的 Gazebo 各拿一張畫面存檔（在容器裡跑）。

  depth.f32     深度相機 /depth_camera 的原始值：float32 公尺、逐列，320×240（大小也寫在 depth.txt）
  rgb.ppm       無人機朝下的彩色相機
  observer.ppm  從後上方看場景的觀察相機

用法：capture.py <輸出資料夾>
"""
import subprocess
import sys
import threading
import time

from gz.msgs.image_pb2 import Image
from gz.transport import Node

out = sys.argv[1]
WAIT_S = 180

# 感測器要等場景載完才會出現；第一次跑時 Gazebo 要先從 Fuel 下載走動的人的模型
deadline = time.monotonic() + WAIT_S
while True:
    topics = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=30).stdout.split()
    rgb = [t for t in topics if t.endswith("/sensor/rgb_camera/image")]
    if rgb and "/depth_camera" in topics and "/observer/image" in topics:
        break
    if time.monotonic() > deadline:
        sys.exit(f"{WAIT_S} 秒內感測器的 topic 沒出現：\n" + "\n".join(topics))
    time.sleep(2)
wanted = {"depth": "/depth_camera", "rgb": rgb[0], "observer": "/observer/image"}

got = {}
events = {k: threading.Event() for k in wanted}
first_seen = {}


def keep(name):
    def callback(msg):
        # 感測器剛啟動的前幾張可能還沒算完，過 2 秒再收
        first_seen.setdefault(name, time.monotonic())
        if time.monotonic() - first_seen[name] > 2 and name not in got:
            got[name] = msg
            events[name].set()
    return callback


node = Node()
for name, topic in wanted.items():
    if not node.subscribe(Image, topic, keep(name)):
        sys.exit(f"訂閱 {topic} 失敗")
for name, event in events.items():
    if not event.wait(WAIT_S):
        sys.exit(f"{WAIT_S} 秒內沒收到 {wanted[name]}")

d = got["depth"]
open(f"{out}/depth.f32", "wb").write(d.data)
open(f"{out}/depth.txt", "w").write(f"{d.width} {d.height}\n")
for name in ("rgb", "observer"):
    m = got[name]
    with open(f"{out}/{name}.ppm", "wb") as f:
        f.write(f"P6\n{m.width} {m.height}\n255\n".encode())
        f.write(m.data)
print("depth", d.width, d.height, d.pixel_format_type, len(d.data), "bytes")
