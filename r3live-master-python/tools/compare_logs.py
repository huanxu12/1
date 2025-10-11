#!/usr/bin/env python3
"""
对齐评测脚本：比较两份 dump_lio_state_to_log 等价日志的差异（姿态/位置/速度/偏置/重力/外参/内参/td）。

典型用法（参见 docs/R3LIVE_Python_Verification_Guide_CN.md）：

1. IMU-only / LIO-only
   python tools/compare_logs.py --ref /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log \
       --test /root/catkin_ws/src/r3live-master/r3live_output_python_lio/lic_lio.log

2. VIO 重投影
   python tools/compare_logs.py --ref cpp_vio.log --test py_vio.log
"""
from __future__ import annotations
import argparse
import numpy as np


def load_log(path: str) -> np.ndarray:
    xs = []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for ln in f:
            parts = ln.strip().split()
            if not parts:
                continue
            try:
                xs.append([float(x) for x in parts])
            except Exception:
                continue
    return np.asarray(xs, dtype=np.float64)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", required=True, help="参考日志（C++ 版本）")
    ap.add_argument("--test", required=True, help="待测日志（Python 版本）")
    args = ap.parse_args()

    ref = load_log(args.ref)
    tst = load_log(args.test)
    if ref.size == 0 or tst.size == 0:
        print("日志为空或无法解析")
        return 1

    n = min(ref.shape[0], tst.shape[0])
    ref = ref[:n]
    tst = tst[:n]

    diff = np.abs(ref - tst)
    mean_abs = diff.mean(axis=0)
    print("逐维平均绝对误差：")
    print(mean_abs)
    print(f"样本数: {n}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
