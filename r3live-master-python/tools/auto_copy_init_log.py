#!/usr/bin/env python3
"""Monitor C++ lic_lio.log and copy it to baseline when updated."""

from __future__ import annotations

import argparse
import shutil
import sys
import time
from pathlib import Path


def copy_log(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)
    print(f"[auto_copy_init_log] copied {src} -> {dst}")


def watch_and_copy(src: Path, dst: Path, interval: float, tail: int | None, continuous: bool) -> None:
    if tail is not None:
        print(f"[auto_copy_init_log] waiting for {tail} stable checks before copy")
    else:
        tail = 1

    stable_count = 0
    last_mtime = None
    while True:
        if src.exists():
            stat = src.stat()
            if stat.st_size > 0:
                if stat.st_mtime != last_mtime:
                    last_mtime = stat.st_mtime
                    stable_count = 0
                else:
                    stable_count += 1
                if stable_count >= tail:
                    copy_log(src, dst)
                    if not continuous:
                        break
                    stable_count = tail  # keep copying on further updates
        time.sleep(interval)


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--src", required=True, help="source lic_lio.log from C++ output")
    parser.add_argument("--dst", required=True, help="destination baseline log path")
    parser.add_argument("--interval", type=float, default=1.0, help="polling interval seconds")
    parser.add_argument(
        "--stable-checks",
        type=int,
        default=2,
        help="number of consecutive unchanged polls before copying",
    )
    parser.add_argument(
        "--continuous",
        action="store_true",
        help="keep watching and copy each time the source file updates",
    )
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    src = Path(args.src).expanduser().resolve()
    dst = Path(args.dst).expanduser().resolve()
    print(f"[auto_copy_init_log] watching {src} -> {dst}")
    try:
        watch_and_copy(src, dst, args.interval, args.stable_checks, args.continuous)
    except KeyboardInterrupt:
        print("[auto_copy_init_log] interrupted")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
