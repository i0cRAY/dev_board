#!/usr/bin/env python3
"""測試用：從開發板程式的錄檔（--record，格式見 src/link/recording.h）算實際頻率和時間差（M3 01）。

用法：recording_stats.py <錄檔>
"""
import statistics
import struct
import sys

HEAD = 20  # TCP 幀表頭（spec §4）
data = open(sys.argv[1], "rb").read()
magic, version = struct.unpack_from("<4sH", data)
if magic != b"DBRC" or version != 2:
    sys.exit("不是版本 2 的錄檔")
at = struct.calcsize("<4sHIHH")
tcp = b""
frames, mavlink = [], {30: [], 32: []}  # (收到的本機時間 s, sim time ms)；30 = ATTITUDE、32 = LOCAL_POSITION_NED
diffs = []
while at + 13 <= len(data):
    kind, now_ns, size = struct.unpack_from("<BqI", data, at)
    body = data[at + 13:at + 13 + size]
    at += 13 + size
    now = now_ns / 1e9
    if kind in (5, 6):  # 種類編號見 src/link/recording.cpp 的 to_code。斷線、連上：下一個位元組是新的幀
        tcp = b""
    elif kind == 1:  # tcp_bytes
        tcp += body
        while len(tcp) >= HEAD:
            payload, _, stamp = struct.unpack_from("<IIQ", tcp)
            if len(tcp) < HEAD + payload:
                break
            tcp = tcp[HEAD + payload:]
            frames.append((now, stamp))
            if mavlink[30]:
                diffs.append(mavlink[30][-1][1] - stamp)
    elif kind == 2:  # mavlink
        i = 0
        while i + 12 <= len(body) and body[i] == 0xFD:  # 一個 datagram 可能有好幾則 MAVLink 2
            length, number = body[i + 1], int.from_bytes(body[i + 7:i + 10], "little")
            if number in mavlink:
                stamp = int.from_bytes(body[i + 10:i + 10 + min(length, 4)], "little")
                mavlink[number].append((now, stamp))
            i += 12 + length + (13 if body[i + 2] & 1 else 0)


def rate(name, samples):
    if len(samples) < 2:
        print(f"{name}: 只收到 {len(samples)} 則")
        return
    gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
    sim = [b[1] - a[1] for a, b in zip(samples, samples[1:])]
    print(f"{name}: {len(samples)} 則，{1 / statistics.fmean(gaps):.1f} Hz，最長間隔 {max(gaps) * 1000:.0f} ms；"
          f"sim time 間隔中位數 {statistics.median(sim):.0f} ms")


rate("深度", frames)
rate("ATTITUDE", mavlink[30])
rate("LOCAL_POSITION_NED", mavlink[32])
if diffs:
    print(f"收到深度幀時，最新 ATTITUDE 的 time_boot_ms − 幀的 timestamp：中位數 {statistics.median(diffs):.0f} ms，"
          f"範圍 {min(diffs):.0f}～{max(diffs):.0f} ms")
