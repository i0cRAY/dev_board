#!/usr/bin/env python3
"""測試用：讓 PX4 SITL 飛到指定位置懸停（M3 01）。在 rescue-px4 容器裡跑，用 fly.sh 啟動。

用法：fly.py <north 公尺> <east 公尺> <相機離地 公尺> [巡航高度 公尺]
  在地上時先解鎖。離目標超過 1 m 時先垂直升到巡航高度（預設是現在的高度和目標高度取大的），平移到正上方，再垂直下降。
  到了切回 Hold 懸停就結束，下次再執行會從那裡接著飛。機頭固定朝東（跟 Gazebo 組的腳本一樣）。
座標是 PX4 的 NED，原點是起飛點：north = Gazebo 世界 +Y，east = 世界 +X。高度假設目標的地面跟起飛點一樣高。
跟 server 用同一個 port 14540，不能同時跑。
"""
import math
import sys
import time

from pymavlink import mavutil

M = mavutil.mavlink
YAW_RAD = math.radians(90.0)
CAMERA_UP_M = 0.09       # 在地上時相機離地：base_link 離地 0.24 m，相機在它下方 0.15 m（x500_rescue）
REACHED_M = 0.15         # 位置差小於這個、而且速度小於 REACHED_MPS，連續 STABLE_S 秒才算到了
REACHED_MPS = 0.1
STABLE_S = 2.0
LINK_LOST_S = 3.0
SETPOINT_S = 0.05        # offboard 要一直收到設定點，不能慢於 2 Hz
IGNORE_ALL_BUT_POSITION_YAW = 0b100111111000
PX4_OFFBOARD = 6
PX4_AUTO, PX4_AUTO_LOITER = 4, 3

link = mavutil.mavlink_connection("udpin:0.0.0.0:14540", source_system=245)
state = {}


def pump(seconds):
    """收訊息到時間到，只留每種最新的一則"""
    end = time.monotonic() + seconds
    while (left := end - time.monotonic()) > 0:
        message = link.recv_match(blocking=True, timeout=left)
        if message is not None:
            state[message.get_type()] = message


def command(name, *params):
    """送指令，等 PX4 接受；拒絕時（例如還沒準備好解鎖）每秒重試，最多 60 秒"""
    number = getattr(M, name)
    for _ in range(60):
        state.pop("COMMAND_ACK", None)
        link.mav.command_long_send(link.target_system, link.target_component, number, 0, *params, *[0] * (7 - len(params)))
        for _ in range(20):
            send_setpoint()
            pump(SETPOINT_S)
            ack = state.get("COMMAND_ACK")
            if ack is not None and ack.command == number and ack.result == M.MAV_RESULT_ACCEPTED:
                return
    sys.exit(f"PX4 沒有接受 {name}")


target = None


def send_setpoint():
    link.mav.set_position_target_local_ned_send(0, link.target_system, link.target_component, M.MAV_FRAME_LOCAL_NED,
                                                IGNORE_ALL_BUT_POSITION_YAW, *target, 0, 0, 0, 0, 0, 0, YAW_RAD, 0)


def go_to(north, east, down, timeout_s=120):
    global target
    target = (north, east, down)
    print(f"飛往 north {north:.2f} east {east:.2f} down {down:.2f}", flush=True)
    deadline = time.monotonic() + timeout_s
    stable_since = None
    p, received = state["LOCAL_POSITION_NED"], time.monotonic()
    while time.monotonic() < deadline:
        send_setpoint()
        state.pop("LOCAL_POSITION_NED", None)
        pump(SETPOINT_S)
        if "LOCAL_POSITION_NED" not in state:  # 不能拿舊位置判斷到了沒
            if time.monotonic() - received > LINK_LOST_S:
                sys.exit(f"{LINK_LOST_S:.0f} 秒沒有收到 PX4 的位置，連線斷了")
            continue
        p, received = state["LOCAL_POSITION_NED"], time.monotonic()
        ok = math.dist((p.x, p.y, p.z), target) < REACHED_M and math.hypot(p.vx, p.vy, p.vz) < REACHED_MPS
        stable_since = (stable_since or time.monotonic()) if ok else None
        if stable_since is not None and time.monotonic() - stable_since > STABLE_S:
            return
    hold()
    sys.exit(f"{timeout_s} 秒內沒有到，差 {math.dist((p.x, p.y, p.z), target):.2f} m，已切回 Hold")


def hold():
    command("MAV_CMD_DO_SET_MODE", M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_AUTO, PX4_AUTO_LOITER)


def main():
    if len(sys.argv) not in (4, 5):
        sys.exit(__doc__)
    north, east, camera_m = map(float, sys.argv[1:4])
    down = -(camera_m - CAMERA_UP_M)
    if link.wait_heartbeat(timeout=10) is None:
        sys.exit("10 秒內沒有收到 PX4 的 heartbeat")
    deadline = time.monotonic() + 60
    while "LOCAL_POSITION_NED" not in state:
        pump(0.5)
        if time.monotonic() > deadline:
            sys.exit("60 秒內 PX4 沒有位置")
    pump(1.5)
    here = state["LOCAL_POSITION_NED"]
    cruise_down = min(here.z, down) if len(sys.argv) == 4 else -float(sys.argv[4])

    global target
    target = (here.x, here.y, here.z)
    for _ in range(20):  # 切 offboard 之前要先有設定點
        send_setpoint()
        pump(SETPOINT_S)
    command("MAV_CMD_DO_SET_MODE", M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_OFFBOARD)
    if not state["HEARTBEAT"].base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
        command("MAV_CMD_COMPONENT_ARM_DISARM", 1)
    if math.hypot(north - here.x, east - here.y) > 1.0:
        go_to(here.x, here.y, cruise_down)
        go_to(north, east, cruise_down)
    go_to(north, east, down)
    hold()
    print("到了，懸停中", flush=True)


main()
