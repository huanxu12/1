#!/usr/bin/env python3
"""环境自检：验证 r3live_core 模块是否可导入与必要符号是否存在。"""
from __future__ import annotations
import importlib
import sys


REQUIRED_FUNCS = [
    "initialize_lio",
    "process_lio_frame",
]


def main():
    try:
        m = importlib.import_module("r3live_core")
    except Exception as e:
        print("[FAIL] 无法导入 r3live_core:", e)
        return 1
    ok = True
    for name in REQUIRED_FUNCS:
        if not hasattr(m, name):
            print(f"[FAIL] 缺少必要函数: {name}")
            ok = False
        else:
            print(f"[OK] {name} 存在")
    if ok:
        print("[PASS] r3live_core 模块基本可用")
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())

