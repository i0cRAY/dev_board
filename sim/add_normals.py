#!/usr/bin/env python3
"""替沒有法向量的 OBJ 補上每個頂點的法向量，直接改寫檔案。頂點和面不變（M3 01）。

用法：add_normals.py <檔案.obj>
只處理面是「f 1 2 3」這種只有頂點編號的檔案；已經有法向量或貼圖座標時報錯，不改檔案。
"""
import math
import sys

path = sys.argv[1]
lines = open(path).read().splitlines()
vertices = [tuple(map(float, line.split()[1:4])) for line in lines if line.startswith("v ")]
faces = [line.split()[1:] for line in lines if line.startswith("f ")]
if not faces or any("/" in index for face in faces for index in face) or any(int(i) < 1 for face in faces for i in face):
    sys.exit(f"{path}: 不是只有正的頂點編號的 OBJ，沒有改")

normals = [[0.0, 0.0, 0.0] for _ in vertices]
for face in faces:
    a, b, c = (vertices[int(i) - 1] for i in face[:3])
    u, v = [b[k] - a[k] for k in range(3)], [c[k] - a[k] for k in range(3)]
    n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])  # 長度是面積的兩倍，大的面權重大
    for i in face:
        for k in range(3):
            normals[int(i) - 1][k] += n[k]

out, written = [], False
for line in lines:
    if line.startswith("f "):
        if not written:  # 法向量要在第一個面之前
            for n in normals:
                length = math.hypot(*n)
                x, y, z = (c / length for c in n) if length > 1e-12 else (0.0, 0.0, 1.0)  # 相鄰的面互相抵消
                out.append(f"vn {x:.6f} {y:.6f} {z:.6f}")
            written = True
        line = "f " + " ".join(f"{i}//{i}" for i in line.split()[1:])
    out.append(line)
open(path, "w").write("\n".join(out) + "\n")
print(f"{path}: 補了 {len(normals)} 個法向量，{len(faces)} 個面不變")
