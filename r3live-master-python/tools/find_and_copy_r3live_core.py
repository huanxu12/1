#!/usr/bin/env python3
from __future__ import annotations
import argparse
import pathlib
import shutil
import sys


def find_modules(root: pathlib.Path):
    patt = ["r3live_core*.so", "r3live_core*.pyd", "r3live_core*.dll", "r3live_core*.dylib"]
    found = []
    for p in patt:
        found.extend(root.rglob(p))
    return found


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--search-root", required=True, help="搜索 r3live_core 的根目录，例如 ../r3live-master-C++/build 或 上层")
    ap.add_argument("--dest", default=".", help="复制目标目录（默认当前目录）")
    args = ap.parse_args()

    root = pathlib.Path(args.search_root).resolve()
    dest = pathlib.Path(args.dest).resolve()
    if not root.exists():
        print(f"[FAIL] 搜索根不存在: {root}")
        return 1
    dest.mkdir(parents=True, exist_ok=True)

    mods = find_modules(root)
    if not mods:
        print(f"[FAIL] 未在 {root} 下找到 r3live_core 模块")
        return 2
    for m in mods:
        target = dest / m.name
        shutil.copy2(m, target)
        print(f"[OK] 已复制: {m} -> {target}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

