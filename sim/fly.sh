#!/bin/bash
# 讓 start.sh 開好的無人機飛到指定位置懸停。用法：sim/fly.sh <north> <east> <相機離地> [巡航高度]，見 fly.py
exec docker exec rescue-px4 python3 "$(cd "$(dirname "$0")" && pwd)/fly.py" "$@"
