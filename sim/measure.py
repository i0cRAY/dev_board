#!/usr/bin/env python3
"""測試用：量 Gazebo 的真值和 PX4 的時間（M3 01）。在 rescue-px4 容器裡跑：

    docker exec rescue-px4 python3 <專案>/sim/measure.py <場景> [秒數，預設 5] [逐筆真值寫到哪個檔案]

印出相機的真實位置（世界座標 ENU）、機身傾角，和 PX4 的 time_boot_ms 跟 Gazebo sim time 差多少。
逐筆真值每行是 sim time（ms）、相機 x、y、z，可以跟假 server 記的 height 照 timestamp 對。用 14540 收 MAVLink，不能跟 fly.py 或 server 同時跑。
"""
import math
import os
import statistics
import sys
import threading
import time

from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node
from pymavlink import mavutil

CAMERA_UP_M = 0.09  # 相機在模型原點上方：base_link 0.24 m，相機在它下方 0.15 m（x500_rescue）
world = sys.argv[1]
seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0

lock = threading.Lock()
sim_ms = None
poses = []


def on_pose(message):
    global sim_ms
    with lock:
        sim_ms = message.header.stamp.sec * 1000 + message.header.stamp.nsec / 1e6
        for p in message.pose:
            if p.name == "x500_rescue_0":
                q = p.orientation
                # 機身 z 軸在世界座標的方向：相機沿著它在模型原點上方 0.09 m
                up = (2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x ** 2 + q.y ** 2))
                o = p.position
                poses.append((sim_ms, o.x + up[0] * CAMERA_UP_M, o.y + up[1] * CAMERA_UP_M, o.z + up[2] * CAMERA_UP_M,
                              math.degrees(math.acos(max(-1.0, min(up[2], 1.0))))))


node = Node()
node.subscribe(Pose_V, f"/world/{world}/dynamic_pose/info", on_pose)
link = mavutil.mavlink_connection("udpin:0.0.0.0:14540")
time.sleep(1.0)
with lock:
    poses.clear()
while link.recv_match(blocking=False) is not None:  # 丟掉量之前排著的舊訊息
    pass
offsets = {"ATTITUDE": [], "LOCAL_POSITION_NED": []}
end = time.monotonic() + seconds
while time.monotonic() < end:
    m = link.recv_match(type=list(offsets), blocking=True, timeout=0.5)
    with lock:
        if m is not None and sim_ms is not None:
            offsets[m.get_type()].append(m.time_boot_ms - sim_ms)
if not poses:
    print("沒有收到 x500_rescue_0 的位置", file=sys.stderr)
    os._exit(1)
for i, name in enumerate(("相機 x（east）m", "相機 y（north）m", "相機 z（高度）m", "傾角 deg")):
    values = [p[i + 1] for p in poses]
    print(f"{name}: 平均 {statistics.fmean(values):.3f}，範圍 {min(values):.3f}～{max(values):.3f}")
for name, values in offsets.items():
    if values:
        print(f"{name}: {len(values) / seconds:.1f} Hz，time_boot_ms − sim time 中位數 {statistics.median(values):.0f} ms，"
              f"範圍 {min(values):.0f}～{max(values):.0f} ms")
if len(sys.argv) > 3:
    with open(sys.argv[3], "w") as f:
        f.writelines(f"{p[0]:.0f} {p[1]:.4f} {p[2]:.4f} {p[3]:.4f}\n" for p in poses)
sys.stdout.flush()
os._exit(0)  # gz.transport 的執行緒不會自己結束
