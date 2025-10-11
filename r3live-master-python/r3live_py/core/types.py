from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Optional
import numpy as np


@dataclass
class ImuSample:
    t: float
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float


@dataclass
class LidarPoint:
    x: float
    y: float
    z: float
    intensity: float
    curvature: float  # 复用为点内相对时间


@dataclass
class LidarFrame:
    t_begin: float
    t_end: float
    points: np.ndarray  # (N,5): x,y,z,intensity,curvature


@dataclass
class ImageFrame:
    t: float
    img: np.ndarray  # (H,W,3) uint8
    K: np.ndarray    # (3,3) double
    dist: np.ndarray # (5,) double


@dataclass
class Tracks:
    ids: np.ndarray         # (M,) int
    pts_prev: np.ndarray    # (M,2) float
    pts_curr: np.ndarray    # (M,2) float
    vel: np.ndarray         # (M,2) float（像素速度）
    valid_mask: np.ndarray  # (M,) bool
    pts_world: Optional[np.ndarray] = None  # (M,3) float，可为空


@dataclass
class PhotometricTrack:
    id: int
    pt_world: np.ndarray     # (3,)
    uv: np.ndarray           # (2,)
    velocity: np.ndarray     # (2,)
    rgb_map: np.ndarray      # (3,)
    rgb_obs: np.ndarray      # (3,)
    rgb_obs_dx: np.ndarray   # (3,)
    rgb_obs_dy: np.ndarray   # (3,)
    rgb_cov: np.ndarray      # (3,3)
    valid: bool = True


@dataclass
class PhotometricMeasurement:
    tracks: List[PhotometricTrack]
    image_time: float


@dataclass
class State:
    """镜像 C++ StatesGroup（29 维），以及协方差与时间。"""

    # 位姿/速度/bg/ba/重力
    rot_end: np.ndarray      # (3,3)
    pos_end: np.ndarray      # (3,)
    vel_end: np.ndarray      # (3,)
    bias_g: np.ndarray       # (3,)
    bias_a: np.ndarray       # (3,)
    gravity: np.ndarray      # (3,)

    # 外参（IMU->Cam）与时间偏移增量
    rot_ext_i2c: np.ndarray  # (3,3)
    pos_ext_i2c: np.ndarray  # (3,)
    td_ext_i2c_delta: float

    # 相机内参（fx,fy,cx,cy）
    cam_intrinsic: np.ndarray  # (4,)

    # 协方差与时间
    cov: np.ndarray          # (29,29)
    last_update_time: float
    td_ext_i2c: float = 0.0


def ensure_np(arr, shape=None, dtype=np.float64):
    a = np.asarray(arr, dtype=dtype)
    if shape is not None and a.shape != shape:
        raise ValueError(f"shape mismatch: expect {shape}, got {a.shape}")
    return a
