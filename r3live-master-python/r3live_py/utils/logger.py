from __future__ import annotations
import os
import math
import numpy as np

from ..core.types import State


def _so3_log(R: np.ndarray) -> np.ndarray:
    """SO(3) 对数映射（角轴向量），与 C++ Sophus::SO3d::log 一致的常见实现。"""
    trace = np.trace(R)
    cos_theta = (trace - 1.0) * 0.5
    cos_theta = np.clip(cos_theta, -1.0, 1.0)
    theta = np.arccos(cos_theta)
    if theta < 1e-8:
        return np.zeros(3, dtype=np.float64)
    omega_hat = (R - R.T) * (0.5 / np.sin(theta))
    return theta * np.array([omega_hat[2, 1], omega_hat[0, 2], omega_hat[1, 0]], dtype=np.float64)


class LioStateLogger:
    """输出与 C++ dump_lio_state_to_log 等价的日志行。"""

    def __init__(self, out_path: str, *, append: bool = False) -> None:
        self.out_path = out_path
        out_dir = os.path.dirname(out_path)
        if out_dir and not os.path.exists(out_dir):
            os.makedirs(out_dir, exist_ok=True)
        mode = "a" if append else "w"
        self._fp = open(out_path, mode, encoding="utf-8")

    def close(self):
        try:
            self._fp.close()
        except Exception:
            pass

    def write(self, state: State, first_imu_time: float, *, timestamp: float | None = None) -> None:
        if first_imu_time is None:
            return
        t_rel = float(timestamp if timestamp is not None else state.last_update_time) - float(first_imu_time)
        rot_angle = _so3_log(np.asarray(state.rot_end, dtype=np.float64))
        rot_ext_angle = _so3_log(np.asarray(state.rot_ext_i2c, dtype=np.float64))
        parts = [
            t_rel,
            *rot_angle.tolist(),
            *np.asarray(state.pos_end, dtype=np.float64).tolist(),
            0.0,
            0.0,
            0.0,
            *np.asarray(state.vel_end, dtype=np.float64).tolist(),
            0.0,
            0.0,
            0.0,
            *np.asarray(state.bias_g, dtype=np.float64).tolist(),
            *np.asarray(state.bias_a, dtype=np.float64).tolist(),
            *np.asarray(state.gravity, dtype=np.float64).tolist(),
            *rot_ext_angle.tolist(),
            *np.asarray(state.pos_ext_i2c, dtype=np.float64).tolist(),
        ]

        ci = np.asarray(state.cam_intrinsic, dtype=np.float64)
        if ci.shape[0] >= 4:
            parts.extend(ci[:4].tolist())
        else:
            parts.extend([0.0, 0.0, 0.0, 0.0])

        parts.append(float(state.td_ext_i2c))

        cov_diag = np.asarray(state.cov, dtype=np.float64).diagonal() if state.cov is not None else np.zeros(29)
        parts.extend(math.sqrt(max(0.0, float(v))) for v in cov_diag)

        parts.extend([0.0, 0.0])  # 预留 cost time（暂未在 Python 端统计）

        line = " ".join(f"{x:.9f}" for x in parts)
        self._fp.write(line + "\n")
        self._fp.flush()
