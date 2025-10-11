from __future__ import annotations
from typing import List, Dict, Any
import numpy as np
from .types import Tracks, ImageFrame


def tracks_to_pod(tracks: Tracks) -> list[dict[str, Any]]:
    """将 Tracks 转为 C++ 期望的轻量结构数组（与 cxx_bindings_spec/vio_api.hpp 对齐）。"""
    ids = np.asarray(tracks.ids)
    prev = np.asarray(tracks.pts_prev)
    curr = np.asarray(tracks.pts_curr)
    vel = np.asarray(tracks.vel)
    mask = np.asarray(tracks.valid_mask)
    out = []
    for i in range(ids.shape[0]):
        if mask[i] if mask.shape[0] > i else True:
            out.append(
                dict(
                    id=int(ids[i]),
                    u_prev=float(prev[i, 0]),
                    v_prev=float(prev[i, 1]),
                    u_curr=float(curr[i, 0]),
                    v_curr=float(curr[i, 1]),
                    du=float(vel[i, 0]),
                    dv=float(vel[i, 1]),
                    valid=True,
                )
            )
    return out


def imageframe_to_pod(img: ImageFrame) -> dict[str, Any]:
    return dict(
        t=float(img.t),
        # 可在 C++ 侧使用全局 K/dist 或额外参数传递
    )

