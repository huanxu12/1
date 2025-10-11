from __future__ import annotations
from typing import Dict, Any, Iterable
import os
import yaml
import numpy as np
import r3live_core
import logging
import sys
import re

LOGGER = logging.getLogger(__name__)

try:
    import rospy  # type: ignore
except ImportError:  # pragma: no cover - optional in non-ROS contexts
    rospy = None


_FLOAT_PATTERN = re.compile(r"[+-]?(?:\d+\.\d*|\d*\.\d+|\d+)(?:[eE][+-]?\d+)?")


def _log_info(msg: str, *args) -> None:
    if rospy is not None:
        try:
            rospy.loginfo(msg % args if args else msg)
            return
        except Exception:
            pass
    LOGGER.info(msg, *args)


def _log_warn(msg: str, *args) -> None:
    if rospy is not None:
        try:
            rospy.logwarn(msg % args if args else msg)
            return
        except Exception:
            pass
    LOGGER.warning(msg, *args)


def _hat(vec: np.ndarray) -> np.ndarray:
    return np.array(
        [[0.0, -vec[2], vec[1]], [vec[2], 0.0, -vec[0]], [-vec[1], vec[0], 0.0]],
        dtype=np.float64,
    )


def _so3_exp(omega: np.ndarray) -> np.ndarray:
    theta = float(np.linalg.norm(omega))
    if theta < 1e-12:
        return np.eye(3, dtype=np.float64)
    axis = omega / theta
    K = _hat(axis)
    return (
        np.eye(3, dtype=np.float64)
        + np.sin(theta) * K
        + (1.0 - np.cos(theta)) * (K @ K)
    )


def _iter_initial_state_paths(cfg: Dict[str, Any]) -> Iterable[str]:
    python_cfg = cfg.get("r3live_python", {}) if isinstance(cfg, dict) else {}
    keys = (
        "initial_state_log",
        "initial_state_path",
        "initial_state",
    )
    for key in keys:
        path = python_cfg.get(key)
        if path:
            yield path
    env_path = os.environ.get("R3LIVE_INITIAL_STATE_LOG")
    if env_path:
        yield env_path
    default_candidates = (
        "/root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log",
        "~/r3live_output/lic_lio.log",
        "/root/r3live_output/lic_lio.log",
    )
    for candidate in default_candidates:
        yield candidate


def _load_log_first_row(path: str) -> np.ndarray:
    expanded = os.path.expandvars(os.path.expanduser(path))
    if not os.path.isfile(expanded):
        raise FileNotFoundError(expanded)
    with open(expanded, "rb") as fp:
        counter = 0
        while True:
            line = fp.readline()
            if not line:
                break
            stripped = line.strip()
            if not stripped:
                continue
            try:
                decoded = stripped.decode("utf-8", errors="ignore")
            except Exception as exc:
                raise ValueError(f"failed to decode log line: {stripped[:32]!r}") from exc
            if counter < 3:
                _log_warn("初始状态日志原始行[%d]: %s", counter, decoded[:80])
            counter += 1
            tokens = _FLOAT_PATTERN.findall(decoded)
            if not tokens:
                continue
            try:
                values = np.asarray([float(tok) for tok in tokens], dtype=np.float64)
            except ValueError as exc:
                raise ValueError(f"failed to parse log line: {decoded[:80]}") from exc
            if values.size == 0:
                continue
            _log_warn("初始状态日志首行示例: %s", decoded[:80])
            return values
    raise ValueError(f"empty log: {expanded}")


def _override_state_from_log(state: State, cfg: Dict[str, Any]) -> None:
    rospy = sys.modules.get("rospy")
    def _info(msg: str, *args) -> None:
        if rospy is not None:
            try:
                rospy.loginfo(msg, *args)
                return
            except Exception:
                pass
        LOGGER.info(msg, *args)

    def _warn(msg: str, *args) -> None:
        _log_warn(msg, *args)

    for path in _iter_initial_state_paths(cfg):
        try:
            row = _load_log_first_row(path)
        except FileNotFoundError:
            continue
        except Exception as exc:  # pragma: no cover - defensive
            _warn("读取初始状态日志失败 %s: %s", path, exc)
            continue

        if row.size < 36:
            _warn("初始状态日志 %s 字段不足，已忽略", path)
            continue

        rot_vec = np.asarray(row[1:4], dtype=np.float64)
        pos = np.asarray(row[4:7], dtype=np.float64)
        vel = np.asarray(row[10:13], dtype=np.float64)
        bias_g = np.asarray(row[16:19], dtype=np.float64)
        bias_a = np.asarray(row[19:22], dtype=np.float64)
        gravity = np.asarray(row[22:25], dtype=np.float64)
        rot_ext_vec = np.asarray(row[25:28], dtype=np.float64)
        pos_ext = np.asarray(row[28:31], dtype=np.float64)

        _info("读取初始状态日志首行字段数: %d", row.size)
        state.rot_end = _so3_exp(rot_vec)
        state.pos_end = pos.copy()
        state.vel_end = vel.copy()
        state.bias_g = bias_g.copy()
        state.bias_a = bias_a.copy()
        state.gravity = gravity.copy()
        _info("override bias_g=%s bias_a=%s gravity=%s", bias_g, bias_a, gravity)
        state.rot_ext_i2c = _so3_exp(rot_ext_vec)
        state.pos_ext_i2c = pos_ext.copy()

        if row.size >= 35:
            cam_intr = np.asarray(row[31:35], dtype=np.float64)
            if cam_intr.shape[0] == 4:
                state.cam_intrinsic = cam_intr.copy()
        if row.size >= 36:
            state.td_ext_i2c = float(row[35])

        cov_start = 36
        cov_end = cov_start + 29
        if row.size >= cov_end:
            std_diag = np.asarray(row[cov_start:cov_end], dtype=np.float64)
            state.cov = np.diag(np.square(std_diag))

        _info("已从日志 %s 载入 LIO 初始状态", os.path.abspath(os.path.expanduser(path)))
        return

    _warn("未找到可用的初始状态日志，将使用默认零初始值")


from ..core.types import State


def load_yaml_params(path: str) -> Dict[str, Any]:
    expanded_path = os.path.expandvars(os.path.expanduser(path))
    with open(expanded_path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _get(cfg: Dict[str, Any], section: str, key: str, default: Any) -> Any:
    return cfg.get(section, {}).get(key, default)


def map_to_lio_params(cfg: Dict[str, Any]) -> r3live_core.LioParams:
    params = r3live_core.LioParams()

    def _get_alias(section: str, keys: Iterable[str], default: Any) -> Any:
        sect = cfg.get(section, {}) if isinstance(cfg, dict) else {}
        for key in keys:
            if key and key in sect and sect[key] is not None:
                return sect[key]
        return default

    params.lio_update_point_step = _get(cfg, "r3live_lio", "lio_update_point_step", params.lio_update_point_step)
    params.max_iteration = _get(cfg, "r3live_lio", "max_iteration", params.max_iteration)
    params.lidar_time_delay = _get(cfg, "r3live_lio", "lidar_time_delay", params.lidar_time_delay)
    params.filter_size_map = _get(cfg, "r3live_lio", "filter_size_map", params.filter_size_map)
    params.fov_degree = _get(cfg, "r3live_lio", "fov_degree", params.fov_degree)
    params.voxel_downsample_size_surf = _get(cfg, "r3live_lio", "filter_size_surf", params.voxel_downsample_size_surf)
    params.voxel_downsample_size_axis_z = _get(cfg, "r3live_lio", "filter_size_surf_z", params.voxel_downsample_size_axis_z)
    params.cube_side_length = _get(cfg, "r3live_lio", "cube_side_length", params.cube_side_length)
    params.maximum_pt_kdtree_dis = _get(cfg, "r3live_lio", "maximum_pt_kdtree_dis", params.maximum_pt_kdtree_dis)
    params.maximum_residual = _get_alias("r3live_lio", ("maximum_residual", "maximum_res_dis"), params.maximum_residual)
    params.planar_check_threshold = _get_alias(
        "r3live_lio",
        ("planar_check_threshold", "planar_check_dis"),
        params.planar_check_threshold,
    )
    params.long_range_point_dis = _get_alias(
        "r3live_lio",
        ("long_range_point_dis", "long_rang_pt_dis"),
        params.long_range_point_dis,
    )
    params.publish_feature_map = _get(cfg, "r3live_lio", "publish_feature_map", params.publish_feature_map)
    params.enable_fov_check = _get(cfg, "r3live_lio", "enable_fov_check", params.enable_fov_check)
    params.enable_downsample = _get(cfg, "r3live_lio", "enable_downsample", params.enable_downsample)

    try:
        _log_info(
            "LIO thresholds loaded: maximum_residual=%.6f planar_check_threshold=%.6f long_range_point_dis=%.6f",
            float(params.maximum_residual),
            float(params.planar_check_threshold),
            float(params.long_range_point_dis),
        )
    except Exception:
        LOGGER.debug(
            "LIO thresholds loaded: maximum_residual=%s planar_check_threshold=%s long_range_point_dis=%s",
            params.maximum_residual,
            params.planar_check_threshold,
            params.long_range_point_dis,
        )
    return params


def map_to_vio_params(cfg: Dict[str, Any]) -> r3live_core.VioParams:
    params = r3live_core.VioParams()
    r = cfg.get("r3live_vio", {})
    c = cfg.get("r3live_common", {})
    params.image_width = r.get("image_width", params.image_width)
    params.image_height = r.get("image_height", params.image_height)
    params.K = np.array(r.get("camera_intrinsic", [863.4241, 0, 640.6808, 0, 863.4171, 518.3392, 0, 0, 1]), dtype=np.float64).reshape(3, 3)
    params.dist = np.array(r.get("camera_dist_coeffs", [-0.1080, 0.1050, -1.2872e-04, 5.7923e-05, -0.0222]), dtype=np.float64)
    params.ext_R = np.array(r.get("camera_ext_R", [1, 0, 0, 0, 1, 0, 0, 0, 1]), dtype=np.float64).reshape(3, 3)
    params.ext_t = np.array(r.get("camera_ext_t", [0, 0, 0]), dtype=np.float64)
    params.estimate_i2c_extrinsic = c.get("estimate_i2c_extrinsic", params.estimate_i2c_extrinsic)
    params.estimate_intrinsic = c.get("estimate_intrinsic", params.estimate_intrinsic)
    params.maximum_vio_tracked_pts = c.get("maximum_vio_tracked_pts", params.maximum_vio_tracked_pts)
    params.image_downsample_ratio = c.get("image_downsample_ratio", params.image_downsample_ratio)
    params.cam_measurement_weight = c.get("cam_measurement_weight", params.cam_measurement_weight)
    params.esikf_iter_times = c.get("esikf_iter_times", params.esikf_iter_times)
    params.huber_outlier_threshold = c.get("huber_outlier_threshold", params.huber_outlier_threshold)
    return params


def make_initial_state(cfg: Dict[str, Any]) -> State:
    rot = np.eye(3, dtype=np.float64)
    zero3 = np.zeros(3, dtype=np.float64)
    cam_K = np.array(
        cfg.get("r3live_vio", {}).get(
            "camera_intrinsic",
            [863.4241, 0, 640.6808, 0, 863.4171, 518.3392, 0, 0, 1],
        ),
        dtype=np.float64,
    ).reshape(3, 3)
    cam_intr = np.array([cam_K[0, 0], cam_K[1, 1], cam_K[0, 2], cam_K[1, 2]], dtype=np.float64)

    ext_R = np.array(
        cfg.get("r3live_vio", {}).get(
            "camera_ext_R",
            [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        ),
        dtype=np.float64,
    ).reshape(3, 3)
    ext_t = np.array(
        cfg.get("r3live_vio", {}).get(
            "camera_ext_t",
            [0.0, 0.0, 0.0],
        ),
        dtype=np.float64,
    )

    td_ext = float(cfg.get("r3live_vio", {}).get("camera_td_ext_i2c", 0.0))

    cov = np.eye(29, dtype=np.float64) * 1e-4
    cov[0:3, 0:3] = np.eye(3) * 1e-5
    cov[3:6, 3:6] = np.eye(3) * 1e-5
    cov[6:9, 6:9] = np.eye(3) * 1e-5
    cov[9:12, 9:12] = np.eye(3) * 1e-3
    cov[12:15, 12:15] = np.eye(3) * 1e-1
    cov[15:18, 15:18] = np.eye(3) * 1e-5
    cov[18:24, 18:24] = np.eye(6) * 1e-3
    cov[24, 24] = 1e-5
    cov[25:29, 25:29] = np.eye(4) * 1e-3

    state = State(
        rot_end=rot,
        pos_end=zero3.copy(),
        vel_end=zero3.copy(),
        bias_g=zero3.copy(),
        bias_a=zero3.copy(),
        gravity=np.array([0.0, 0.0, 9.805], dtype=np.float64),
        rot_ext_i2c=ext_R,
        pos_ext_i2c=ext_t,
        td_ext_i2c_delta=0.0,
        cam_intrinsic=cam_intr,
        cov=cov,
        last_update_time=0.0,
        td_ext_i2c=td_ext,
    )
    _override_state_from_log(state, cfg)
    return state
