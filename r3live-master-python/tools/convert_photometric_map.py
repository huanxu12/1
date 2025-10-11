#!/usr/bin/env python3
"""Convert R3LIVE 彩色地图 PCD 为包含 points/colors/views 的 NPZ."""
from __future__ import annotations

import argparse
import numpy as np
from pathlib import Path
import re

def _load_pcd(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Load binary/ASCII PCD (x y z rgb) and return (points, colors)."""
    with path.open("rb") as fp:
        header_lines: list[str] = []
        data_format: str | None = None
        while True:
            line = fp.readline()
            if not line:
                raise ValueError("PCD header incomplete")
            header_lines.append(line.decode("ascii", errors="ignore").strip())
            if line.startswith(b"DATA"):
                lower = line.decode("ascii", errors="ignore").lower()
                if "binary" in lower:
                    data_format = "binary"
                elif "ascii" in lower:
                    data_format = "ascii"
                else:
                    raise ValueError(f"Unsupported PCD DATA format: {line!r}")
                break
        if data_format is None:
            raise ValueError("未找到 DATA 字段，无法判断 PCD 格式")
        header = "\n".join(header_lines)
        match = None
        for key in ("POINTS", "WIDTH"):
            match = re.search(rf"{key}\s+(\d+)", header)
            if match:
                break
        if not match:
            raise ValueError("PCD header 缺少 POINTS/WIDTH")
        count = int(match.group(1))
        if count <= 0:
            raise ValueError("PCD 点数量无效")

        if data_format == "binary":
            data = fp.read()
            arr = np.frombuffer(data, dtype=np.float32)
            if arr.size % 4 != 0:
                raise ValueError("PCD 二进制数据列数不为 4 的倍数")
            arr = arr.reshape(-1, 4)
        else:
            # ASCII：重新读取并跳过头部行
            arr = np.loadtxt(path, skiprows=len(header_lines), dtype=np.float64)
            if arr.ndim == 1:
                arr = arr.reshape(1, -1)
            if arr.shape[1] < 4:
                raise ValueError("PCD ASCII 数据列数不足 4")
        if arr.shape[0] != count:
            raise ValueError(
                f"PCD 数据点数量 {arr.shape[0]} 与 header {count} 不一致"
            )
        xyz = arr[:, :3].astype(np.float64, copy=False)
        rgb_float = arr[:, 3]
        if rgb_float.dtype != np.float32:
            rgb_float = rgb_float.astype(np.float32)
        rgb_uint = rgb_float.view(np.uint32)
        r = ((rgb_uint >> 16) & 0xFF).astype(np.float64)
        g = ((rgb_uint >> 8) & 0xFF).astype(np.float64)
        b = (rgb_uint & 0xFF).astype(np.float64)
        colors = np.stack([r, g, b], axis=1)
        return xyz, colors

def convert(pcd_path: Path, output_path: Path, default_views: int) -> tuple[int, Path]:
    points, colors = _load_pcd(pcd_path)
    points = points.astype(np.float64, copy=False)
    colors = colors.astype(np.float64, copy=False)
    views = np.full(points.shape[0], default_views, dtype=np.int32)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("wb") as fp:
        np.savez(fp, points=points, colors=colors, views=views)
    return points.shape[0], output_path

def main() -> None:
    parser = argparse.ArgumentParser(
        description="将 R3LIVE 导出的 rgb_pt.pcd 转换为 NPZ (points/colors/views).")
    parser.add_argument(
        "--pcd",
        required=True,
        type=Path,
        help="输入的 PCD 文件路径 (通常为 rgb_pt.pcd)",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="输出 NPZ 文件路径，默认与 PCD 同目录的 test.r3live",
    )
    parser.add_argument(
        "--views",
        type=int,
        default=1,
        help="NPZ 中 views 字段的默认值 (默认 1)",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="若目标文件存在则覆盖",
    )
    args = parser.parse_args()

    pcd_path: Path = args.pcd.expanduser().resolve()
    if not pcd_path.is_file():
        raise SystemExit(f"PCD 文件不存在: {pcd_path}")

    output_path: Path
    if args.output:
        output_path = args.output.expanduser().resolve()
    else:
        output_path = pcd_path.with_name("test.r3live")
    if output_path.exists() and not args.overwrite:
        raise SystemExit(
            f"目标文件已存在: {output_path}\n如需覆盖，请添加 --overwrite"
        )

    count, out_path = convert(pcd_path, output_path, args.views)
    print(f"已写入 {out_path}，点数量={count}，views 默认值={args.views}")

if __name__ == "__main__":
    main()
