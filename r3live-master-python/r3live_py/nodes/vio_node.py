#!/usr/bin/env python3
from __future__ import annotations
import gc
import os
import threading
import math
import time
from collections import deque
from typing import Deque, List
import numpy as np
import cv2
import rospy
from sensor_msgs.msg import Imu, Image, PointCloud2
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

from ..utils.ros_numpy_bridge import (
    imu_msg_to_sample,
    image_msg_to_cv2,
    pointcloud2_to_numpy,
)
from ..utils.params import load_yaml_params, map_to_vio_params, map_to_lio_params, make_initial_state
from ..utils.logger import LioStateLogger
from ..utils.cost_time_logger import CostTimeLogger
from ..modules.classic.esikf_estimator import Estimator
from ..modules.classic.visual_frontend import LKVisualFrontend
from ..core.types import (
    ImuSample,
    State,
    ImageFrame,
    Tracks,
    PhotometricMeasurement,
    PhotometricTrack,
)
from r3live_core import GlobalMapHandle


def _rot_to_quat(R: np.ndarray) -> np.ndarray:
    """SO(3) -> quaternion (w, x, y, z)."""
    R = np.asarray(R, dtype=np.float64)
    tr = np.trace(R)
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    else:
        if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            qw = (R[2, 1] - R[1, 2]) / s
            qx = 0.25 * s
            qy = (R[0, 1] + R[1, 0]) / s
            qz = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            qw = (R[0, 2] - R[2, 0]) / s
            qx = (R[0, 1] + R[1, 0]) / s
            qy = 0.25 * s
            qz = (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
            qw = (R[1, 0] - R[0, 1]) / s
            qx = (R[0, 2] + R[2, 0]) / s
            qy = (R[1, 2] + R[2, 1]) / s
            qz = 0.25 * s
    return np.array([qw, qx, qy, qz], dtype=np.float64)


class VioNode:
    def __init__(self):
        self.imu_buf: Deque[ImuSample] = deque()
        self.img_buf: Deque[Image] = deque()
        self.lock = threading.Lock()
        self.map_lock = threading.Lock()
        self.map_points: np.ndarray | None = None  # (N,3)
        self.first_imu_time: float | None = None
        self._log_lines = 0

        config_path = rospy.get_param("~config_file", rospy.search_param("r3live_config.yaml") or "")
        if not config_path:
            rospy.logwarn("未指定 config_file，节点将使用默认参数")
            cfg: dict = {}
        else:
            cfg = load_yaml_params(config_path)

        python_cfg = cfg.get("r3live_python", {}) if isinstance(cfg, dict) else {}

        vio_params = map_to_vio_params(cfg)
        lio_params = map_to_lio_params(cfg) if cfg else None
        init_state = make_initial_state(cfg)
        self.est = Estimator()
        init_kwargs = {"vio_params": vio_params}
        if lio_params is not None:
            init_kwargs["lio_params"] = lio_params
        self.est.initialize(init_kwargs, init_state)
        self.state = init_state

        self.frontend = LKVisualFrontend()
        self.frontend.configure_camera(vio_params.K, vio_params.dist)

        self.cam_K = vio_params.K
        self.cam_dist = vio_params.dist

        imu_topic = rospy.get_param("~imu_topic", "/livox/imu")
        img_topic = rospy.get_param("~image_topic", "/camera/image_color")
        map_topic = rospy.get_param("~lio_map_topic", "/Laser_map")
        self.sub_imu = rospy.Subscriber(imu_topic, Imu, self.cb_imu, queue_size=20000)
        self.sub_img = rospy.Subscriber(img_topic, Image, self.cb_img, queue_size=50)
        self.sub_map = rospy.Subscriber(map_topic, PointCloud2, self.cb_map, queue_size=1)

        self.pub_odom = rospy.Publisher("/camera_odom", Odometry, queue_size=10)
        self.pub_path = rospy.Publisher("/camera_path", Path, queue_size=10)
        self.path_msg = Path()
        self.path_msg.header.frame_id = rospy.get_param("~world_frame", "world")
        self.world_frame = self.path_msg.header.frame_id

        self.photo_debug = bool(rospy.get_param("~photo_debug", bool(int(os.environ.get("R3LIVE_PHOTO_DBG", "0")))))
        self.photo_dump_path = rospy.get_param("~photo_dump_path", os.environ.get("R3LIVE_PHOTO_DUMP_PATH", ""))
        self.photo_dump_once = bool(rospy.get_param("~photo_dump_once", bool(int(os.environ.get("R3LIVE_PHOTO_DUMP_ONCE", "0")))))
        self._photo_dumped = False

        log_dir_param = rospy.get_param("~log_dir", rospy.get_param("~map_output_dir", "output"))
        log_dir = os.path.expanduser(os.path.expandvars(str(log_dir_param)))
        if not os.path.isabs(log_dir):
            log_dir = os.path.abspath(log_dir)
        default_log_path = os.path.join(log_dir, "lic_lio.log")
        log_path_param = rospy.get_param("~lio_log_path", default_log_path)
        log_path_expanded = os.path.expanduser(os.path.expandvars(str(log_path_param)))
        if not os.path.isabs(log_path_expanded):
            log_path = os.path.join(log_dir, log_path_expanded)
        else:
            log_path = log_path_expanded
        append_log = bool(rospy.get_param("~lio_log_append", False))
        # 当 append=False 时使用写模式，保证单次运行产出干净日志；
        # 若需要与 LIO 节点共用同一个文件，可在 launch 中显式开启 append。
        self.lio_logger = LioStateLogger(log_path, append=append_log)
        self.cost_logger = CostTimeLogger(os.path.join(log_dir, "cost_time_logger.log"), append=True)

        self.prev_image: np.ndarray | None = None
        self.prev_pts: np.ndarray | None = None

        self.max_assoc_points = int(rospy.get_param("~vio_map_max_points", 60000))
        self.max_assoc_perp = float(rospy.get_param("~vio_assoc_max_perp", 0.3))
        self.max_assoc_depth = float(rospy.get_param("~vio_assoc_max_depth", 40.0))
        self.min_assoc_depth = float(rospy.get_param("~vio_assoc_min_depth", 0.3))
        self.photometric_cov = np.eye(3, dtype=np.float64) * 0.01
        self.record_offline_map = bool(rospy.get_param("~record_offline_map", False))
        self._offline_pts: dict[int, dict] = {}
        self._offline_map_path = os.path.join(log_dir, "test.r3live")
        self._rgb_pts_path = os.path.join(log_dir, "rgb_pt.pcd")
        self._global_map: GlobalMapHandle | None = None
        if self.record_offline_map:
            try:
                self._global_map = GlobalMapHandle()
            except Exception as exc:
                rospy.logwarn("r3live_py_vio: 初始化 GlobalMapHandle 失败: %s", exc)

        rospy.on_shutdown(self._cleanup)

        # Photometric reference map（来自 C++ 彩色地图或离线导出的 NPZ/PCD）
        default_photo_path = python_cfg.get("photometric_map_path")
        env_photo_path = os.environ.get("R3LIVE_PHOTO_MAP", "")
        photo_map_param = rospy.get_param("~photometric_map_path", "")
        self._photometric_map_path = (
            str(photo_map_param)
            if photo_map_param
            else (env_photo_path if env_photo_path else (default_photo_path or ""))
        )
        self._photometric_map_resolution = float(
            rospy.get_param("~photometric_map_resolution",
                             python_cfg.get("photometric_map_resolution", 0.2))
        )
        self._photo_map_points: np.ndarray | None = None
        self._photo_map_colors: np.ndarray | None = None
        self._photo_grid: dict[tuple[int, int, int], list[int]] = {}
        self._photo_map_batch_size = int(
            rospy.get_param(
                "~photometric_map_batch_size",
                python_cfg.get("photometric_map_batch_size", 200000),
            )
        )
        if self._photo_map_batch_size <= 0:
            self._photo_map_batch_size = 200000
        if self._photometric_map_path:
            self._load_photometric_reference(self._photometric_map_path)

    def cb_imu(self, msg: Imu):
        sample = imu_msg_to_sample(msg)
        with self.lock:
            self.imu_buf.append(sample)
            if self.first_imu_time is None:
                self.first_imu_time = float(sample.t)

    def cb_img(self, msg: Image):
        with self.lock:
            self.img_buf.append(msg)

    def cb_map(self, msg: PointCloud2):
        pts = pointcloud2_to_numpy(msg)
        if pts.size == 0:
            return
        xyz = np.asarray(pts[:, :3], dtype=np.float64)
        if xyz.shape[0] > self.max_assoc_points:
            idx = np.random.choice(xyz.shape[0], self.max_assoc_points, replace=False)
            xyz = xyz[idx]
        else:
            xyz = xyz.copy()
        with self.map_lock:
            self.map_points = xyz

    # ------------------------------------------------------------------
    def _load_photometric_reference(self, path: str) -> None:
        expanded = os.path.expanduser(os.path.expandvars(str(path)))
        if not os.path.isfile(expanded):
            rospy.logwarn("r3live_py_vio: photometric map %s 不存在", expanded)
            return
        lower = expanded.lower()
        pending_points: np.ndarray | None = None
        pending_colors: np.ndarray | None = None
        npz_handle = None

        def close_npz() -> None:
            nonlocal npz_handle
            if npz_handle is not None:
                npz_handle.close()
                npz_handle = None
        if self._global_map is not None:
            try:
                if lower.endswith(".r3live"):
                    self._global_map.load_r3live(expanded)
                elif lower.endswith(".npz"):
                    npz_handle = np.load(expanded, mmap_mode="r", allow_pickle=False)
                    pending_points = npz_handle.get("points")
                    pending_colors = npz_handle.get("colors")
            except Exception as exc:
                rospy.logwarn("r3live_py_vio: 预载 GlobalMap 数据失败 %s: %s", expanded, exc)
        try:
            if lower.endswith(".npz") or lower.endswith(".r3live"):
                if pending_points is None or pending_colors is None:
                    npz_handle = np.load(expanded, mmap_mode="r", allow_pickle=True)
                    pending_points = npz_handle.get("points")
                    pending_colors = npz_handle.get("colors")
                if pending_points is None or pending_colors is None:
                    raise KeyError("npz 缺少 points/colors")
                points = np.asarray(pending_points, dtype=np.float64)
                colors = np.asarray(pending_colors, dtype=np.float64)
            elif lower.endswith(".npy"):
                loaded = np.load(expanded, allow_pickle=True)
                if not isinstance(loaded, np.ndarray) or loaded.shape[-1] != 6:
                    raise ValueError("Photometric map .npy 需为 (N,6)[xyzrgb]")
                points = np.asarray(loaded[:, :3], dtype=np.float64)
                colors = np.asarray(loaded[:, 3:], dtype=np.float64)
            else:
                rospy.logwarn("r3live_py_vio: photometric map %s 格式暂不支持 (仅支持 .npz/.npy)", expanded)
                close_npz()
                return
        except Exception as exc:
            fallback_used = False
            if lower.endswith(".r3live"):
                pcd_candidate = os.path.join(os.path.dirname(expanded), "rgb_pt.pcd")
                if os.path.isfile(pcd_candidate):
                    fallback_used = self._load_photometric_pcd(pcd_candidate)
                    if fallback_used:
                        rospy.logwarn(
                            "r3live_py_vio: %s 解析失败 (%s)，已退回读取 %s",
                            expanded,
                            exc,
                            pcd_candidate,
                        )
                        return
            rospy.logwarn("r3live_py_vio: 读取 photometric map 失败 %s: %s", expanded, exc)
            close_npz()
            return

        if points.ndim != 2 or points.shape[1] != 3:
            rospy.logwarn("r3live_py_vio: photometric map points 维度异常: %s", points.shape)
            close_npz()
            return
        if colors.ndim != 2 or colors.shape[1] not in (3, 4):
            rospy.logwarn("r3live_py_vio: photometric map colors 维度异常: %s", colors.shape)
            close_npz()
            return
        if colors.shape[1] == 4:
            colors = colors[:, :3]

        if points.shape[0] != colors.shape[0]:
            rospy.logwarn(
                "r3live_py_vio: photometric map 点/颜色数量不一致 points=%d colors=%d",
                points.shape[0],
                colors.shape[0],
            )
            close_npz()
            return

        if self._global_map is not None and lower.endswith(".npz") and pending_points is not None and pending_colors is not None:
            try:
                self._append_points_in_batches(pending_points, pending_colors)
            except Exception:
                close_npz()
                raise

        self._photo_map_points = points.astype(np.float64, copy=False)
        self._photo_map_colors = colors.astype(np.float64, copy=False)
        self._photo_grid = self._build_photo_grid(self._photo_map_points)
        rospy.loginfo(
            "r3live_py_vio: photometric map 载入成功 %s, 点数=%d, 分辨率=%.3f m",
            expanded,
            self._photo_map_points.shape[0],
            self._photometric_map_resolution,
        )
        close_npz()

    def _append_points_in_batches(self, points: np.ndarray, colors: np.ndarray) -> None:
        total_pts = int(points.shape[0])
        batch = max(1, min(self._photo_map_batch_size, total_pts))
        rospy.loginfo(
            "r3live_py_vio: 预载 Global_map 点云 %d 个, 批大小 %d",
            total_pts,
            batch,
        )
        appended = 0
        while appended < total_pts and not rospy.is_shutdown():
            end = min(appended + batch, total_pts)
            pts_chunk = np.asarray(points[appended:end], dtype=np.float64)
            cols_chunk = np.asarray(colors[appended:end, :3], dtype=np.float64)
            try:
                self._global_map.append_points(
                    pts_chunk.tolist(), cols_chunk.tolist(), timestamp=0.0
                )
            except Exception as exc:
                rospy.logwarn(
                    "r3live_py_vio: 批量写入 Global_map 失败 [%d:%d]: %s",
                    appended,
                    end,
                    exc,
                )
                raise
            appended = end
            if total_pts >= batch and appended < total_pts:
                rospy.loginfo(
                    "r3live_py_vio: 已加载 %d/%d 个 Global_map 点",
                    appended,
                    total_pts,
                )
            del pts_chunk
            del cols_chunk
            gc.collect()

    def _build_photo_grid(self, points: np.ndarray) -> dict[tuple[int, int, int], list[int]]:
        grid: dict[tuple[int, int, int], list[int]] = {}
        res = max(self._photometric_map_resolution, 1e-3)
        cells = np.floor(points / res).astype(np.int64)
        for idx, cell in enumerate(cells):
            key = (int(cell[0]), int(cell[1]), int(cell[2]))
            grid.setdefault(key, []).append(idx)
        return grid

    def _load_photometric_pcd(self, path: str) -> bool:
        try:
            with open(path, "rb") as fp:
                header_lines = []
                while True:
                    line = fp.readline()
                    if not line:
                        raise ValueError("PCD header incomplete")
                    header_lines.append(line.decode("ascii", errors="ignore").strip())
                    if line.startswith(b"DATA"):
                        break
                header = "\n".join(header_lines)
                match = None
                for key in ("POINTS", "WIDTH"):
                    import re

                    match = re.search(rf"{key}\s+(\d+)", header)
                    if match:
                        break
                if not match:
                    raise ValueError("PCD header缺少 POINTS/ WIDTH")
                count = int(match.group(1))
                data = fp.read()
            if count <= 0:
                raise ValueError("PCD 点数量无效")
            arr = np.frombuffer(data, dtype=np.float32)
            if arr.size % 4 != 0:
                raise ValueError("PCD 数据大小异常")
            arr = arr.reshape(-1, 4)
            xyz = arr[:, :3].astype(np.float64)
            rgb_uint = arr[:, 3].view(np.uint32)
            r = ((rgb_uint >> 16) & 0xFF).astype(np.float64)
            g = ((rgb_uint >> 8) & 0xFF).astype(np.float64)
            b = (rgb_uint & 0xFF).astype(np.float64)
            colors = np.stack([r, g, b], axis=1)
        except Exception as exc:
            try:
                text = open(path, "r", encoding="utf-8").read()
                import re

                match = re.search(r"POINTS\s+(\d+)", text)
                if not match:
                    match = re.search(r"WIDTH\s+(\d+)", text)
                if not match:
                    raise
                count = int(match.group(1))
                import numpy.lib.recfunctions as rfn

                arr = np.loadtxt(path, skiprows=text.count("\n"), dtype=float)
                if arr.ndim == 1:
                    arr = arr.reshape(1, -1)
                if arr.shape[1] < 4:
                    raise ValueError("PCD ASCII 格式需要至少4列")
                xyz = arr[:, :3].astype(np.float64)
                rgb_float = arr[:, 3].astype(np.float32)
                rgb_uint = rgb_float.view(np.uint32)
                r = ((rgb_uint >> 16) & 0xFF).astype(np.float64)
                g = ((rgb_uint >> 8) & 0xFF).astype(np.float64)
                b = (rgb_uint & 0xFF).astype(np.float64)
                colors = np.stack([r, g, b], axis=1)
            except Exception:
                rospy.logwarn("r3live_py_vio: 读取 PCD 彩色地图失败 %s: %s", path, exc)
                return False

        self._photo_map_points = xyz
        self._photo_map_colors = colors
        self._photo_grid = self._build_photo_grid(self._photo_map_points)
        rospy.loginfo(
            "r3live_py_vio: photometric map 来自 %s, 点数=%d, 分辨率=%.3f m",
            path,
            self._photo_map_points.shape[0],
            self._photometric_map_resolution,
        )
        return True

    def _lookup_photo_color(self, position: np.ndarray) -> np.ndarray | None:
        if self._photo_map_points is None or self._photo_map_colors is None or not self._photo_grid:
            return None
        res = max(self._photometric_map_resolution, 1e-3)
        base = np.floor(position / res).astype(np.int64)
        best_idx = -1
        best_dist = float("inf")

        def _search(radius: int) -> bool:
            nonlocal best_idx, best_dist
            found = False
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    for dz in range(-radius, radius + 1):
                        key = (int(base[0] + dx), int(base[1] + dy), int(base[2] + dz))
                        candidates = self._photo_grid.get(key)
                        if not candidates:
                            continue
                        for cid in candidates:
                            dist = float(np.linalg.norm(self._photo_map_points[cid] - position))
                            if dist < best_dist:
                                best_dist = dist
                                best_idx = cid
                                found = True
            return found

        for radius in range(0, 4):  # 查找半径 0~3（最多 0.6-0.8m）
            if _search(radius) and best_dist <= res * (radius + 1):
                break

        if best_idx < 0:
            return None
        return self._photo_map_colors[best_idx]

    def spin(self):
        rate = rospy.Rate(50)
        while not rospy.is_shutdown():
            with self.lock:
                img_msg = self.img_buf.popleft() if self.img_buf else None

            if img_msg is None:
                rate.sleep()
                continue

            t_img = img_msg.header.stamp.to_sec()
            curr_img = image_msg_to_cv2(img_msg)
            img_float = curr_img.astype(np.float64)
            grad_x = np.stack(
                [cv2.Sobel(img_float[:, :, c], cv2.CV_64F, 1, 0, ksize=3) for c in range(3)],
                axis=2,
            )
            grad_y = np.stack(
                [cv2.Sobel(img_float[:, :, c], cv2.CV_64F, 0, 1, ksize=3) for c in range(3)],
                axis=2,
            )

            td_offset = float(self.state.td_ext_i2c)
            predict_time = t_img + td_offset

            with self.lock:
                imu_seq: List[ImuSample] = []
                insufficient_imu = False
                if not self.imu_buf or self.imu_buf[-1].t < predict_time:
                    self.img_buf.appendleft(img_msg)
                    insufficient_imu = True
                else:
                    while self.imu_buf and self.imu_buf[0].t <= predict_time:
                        imu_seq.append(self.imu_buf.popleft())
                    if not imu_seq:
                        insufficient_imu = True

            if insufficient_imu:
                rate.sleep()
                continue

            frame_start = time.perf_counter()
            wait_duration = 0.0
            track_duration = 0.0
            esikf_duration = 0.0
            photo_duration = 0.0

            predict_start = time.perf_counter()
            self.state = self.est.predict(self.state, imu_seq, predict_time)
            predict_duration = time.perf_counter() - predict_start
            wait_duration = predict_start - frame_start
            self._log_state("predict", self.state)

            if self.prev_image is None:
                bootstrap = self.frontend.track(curr_img, curr_img, None, None)
                self.prev_image = curr_img
                self.prev_pts = bootstrap.pts_curr
                self.prev_ids = bootstrap.ids
                self.cost_logger.record("Wait", wait_duration * 1000.0)
                self.cost_logger.record("Predict", predict_duration * 1000.0)
                self.cost_logger.record("Frame", (time.perf_counter() - frame_start) * 1000.0)
                self.cost_logger.flush()
                rate.sleep()
                continue

            prev_pts = self.prev_pts if self.prev_pts is not None else np.zeros((0, 2), dtype=np.float32)
            prev_ids = self.prev_ids if self.prev_ids is not None else None
            track_start = time.perf_counter()
            tracks = self.frontend.track(self.prev_image, curr_img, prev_pts, prev_ids)
            track_duration = time.perf_counter() - track_start

            if tracks.ids.size == 0:
                bootstrap = self.frontend.track(curr_img, curr_img, None, None)
                self.prev_image = curr_img
                self.prev_pts = bootstrap.pts_curr
                self.prev_ids = bootstrap.ids
                frame_duration = time.perf_counter() - frame_start
                self._record_costs(
                    wait_ms=wait_duration * 1000.0,
                    predict_ms=predict_duration * 1000.0,
                    track_ms=track_duration * 1000.0,
                    ransac_ms=0.0,
                    esikf_ms=0.0,
                    photo_ms=0.0,
                    render_ms=0.0,
                    mvs_ms=0.0,
                    total_ms=frame_duration * 1000.0,
                )
                self.publish_odom_and_path(self.state, predict_time)
                rate.sleep()
                continue

            ransac_duration = 0.0
            if tracks.ids.size >= 8:
                ransac_start = time.perf_counter()
                try:
                    E, mask = cv2.findEssentialMat(
                        tracks.pts_prev,
                        tracks.pts_curr,
                        self.cam_K,
                        method=cv2.RANSAC,
                        prob=0.999,
                        threshold=1.0,
                    )
                    ransac_duration = time.perf_counter() - ransac_start
                    if mask is not None:
                        mask = mask.reshape(-1).astype(bool)
                        if mask.shape[0] == tracks.ids.shape[0] and mask.any():
                            tracks = Tracks(
                                ids=tracks.ids[mask],
                                pts_prev=tracks.pts_prev[mask],
                                pts_curr=tracks.pts_curr[mask],
                                vel=tracks.vel[mask],
                                valid_mask=tracks.valid_mask[mask],
                                pts_world=None if tracks.pts_world is None else tracks.pts_world[mask],
                            )
                except cv2.error:
                    ransac_duration = time.perf_counter() - ransac_start

            assoc_start = time.perf_counter()
            tracks = self._associate_tracks_with_map(tracks, self.state)
            assoc_duration = time.perf_counter() - assoc_start

            img_frame = ImageFrame(t=predict_time, img=curr_img, K=self.cam_K, dist=self.cam_dist)
            prev_state = self.state
            esikf_start = time.perf_counter()
            self.state = self.est.update_with_vision(self.state, tracks, img_frame)
            esikf_duration = time.perf_counter() - esikf_start
            self._log_state("vision", self.state)

            photometric_meas = self._build_photometric_measurement(
                tracks, img_float, grad_x, grad_y, predict_time
            )
            photo_start = time.perf_counter()
            self.state = self.est.update_with_photometric(self.state, photometric_meas)
            photo_duration = time.perf_counter() - photo_start
            if self.record_offline_map and photometric_meas is not None:
                # 汇总 photometric 观测用于离线彩色地图导出
                self._update_offline_points(tracks, photometric_meas)
            self._log_state("photometric", self.state)

            self.publish_odom_and_path(self.state, predict_time)

            self.prev_image = curr_img
            self.prev_pts = tracks.pts_curr
            self.prev_ids = tracks.ids
            frame_duration = time.perf_counter() - frame_start
            self._record_costs(
                wait_ms=wait_duration * 1000.0,
                predict_ms=predict_duration * 1000.0,
                track_ms=track_duration * 1000.0,
                ransac_ms=(ransac_duration + assoc_duration) * 1000.0,
                esikf_ms=esikf_duration * 1000.0,
                photo_ms=photo_duration * 1000.0,
                render_ms=0.0,
                mvs_ms=0.0,
                total_ms=frame_duration * 1000.0,
            )
            rate.sleep()

    def publish_odom_and_path(self, state: State, stamp: float):
        odom = Odometry()
        odom.header.stamp = rospy.Time.from_sec(stamp)
        odom.header.frame_id = self.world_frame
        odom.child_frame_id = "camera"
        odom.pose.pose.position.x = float(state.pos_end[0])
        odom.pose.pose.position.y = float(state.pos_end[1])
        odom.pose.pose.position.z = float(state.pos_end[2])
        quat = _rot_to_quat(state.rot_end)
        odom.pose.pose.orientation.w = float(quat[0])
        odom.pose.pose.orientation.x = float(quat[1])
        odom.pose.pose.orientation.y = float(quat[2])
        odom.pose.pose.orientation.z = float(quat[3])
        self.pub_odom.publish(odom)

        ps = PoseStamped()
        ps.header = odom.header
        ps.pose = odom.pose.pose
        self.path_msg.header.stamp = odom.header.stamp
        self.path_msg.poses.append(ps)
        self.pub_path.publish(self.path_msg)

    def _log_state(self, stage: str, state: State) -> None:
        if self.first_imu_time is None:
            return
        try:
            self.lio_logger.write(state, self.first_imu_time)
            self._log_lines += 1
            if self._log_lines % 200 == 0:
                rospy.loginfo("r3live_py_vio: %s logged %d lines", stage, self._log_lines)
        except Exception as exc:
            rospy.logwarn("r3live_py_vio: failed to log %s state: %s", stage, exc)

    def _record_costs(
        self,
        *,
        wait_ms: float,
        predict_ms: float,
        track_ms: float,
        ransac_ms: float,
        esikf_ms: float,
        photo_ms: float,
        render_ms: float,
        mvs_ms: float,
        total_ms: float,
    ) -> None:
        self.cost_logger.record("Wait", wait_ms)
        self.cost_logger.record("Predict", predict_ms)
        self.cost_logger.record("Track_img", track_ms)
        self.cost_logger.record("Ransac", ransac_ms)
        self.cost_logger.record("Vio_f2f", esikf_ms)
        self.cost_logger.record("Vio_f2m", photo_ms)
        self.cost_logger.record("Render", render_ms)
        self.cost_logger.record("Mvs_record", mvs_ms)
        self.cost_logger.record("Frame", total_ms)
        self.cost_logger.flush()

    def _cleanup(self) -> None:
        try:
            self.cost_logger.close()
        except Exception:
            pass
        if self.record_offline_map:
            self._export_offline_map()

    def _update_offline_points(self, tracks: Tracks, measurement: PhotometricMeasurement | None) -> None:
        if tracks.ids.size == 0 or tracks.pts_world is None:
            return
        ids = np.asarray(tracks.ids, dtype=np.int64)
        pts_world = np.asarray(tracks.pts_world, dtype=np.float64)
        if pts_world.ndim != 2 or pts_world.shape[0] != ids.shape[0]:
            return
        valid = np.asarray(tracks.valid_mask) if tracks.valid_mask is not None else np.ones(ids.shape[0], dtype=bool)
        sel_idx = np.nonzero(valid)[0]
        if sel_idx.size == 0:
            return
        ids_sel = ids[sel_idx]
        pts_sel = pts_world[sel_idx]
        colors = self.est.get_photometric_map_colors(ids_sel)
        if colors is None or len(colors) != sel_idx.size:
            fallback = {}
            if measurement is not None:
                for tr in measurement.tracks:
                    fallback[int(tr.id)] = np.asarray(tr.rgb_obs, dtype=np.float64)
            colors = [fallback.get(int(pid), np.zeros(3, dtype=np.float64)) for pid in ids_sel]
        colors_arr = np.asarray(colors, dtype=np.float64)
        if self._global_map is not None:
            try:
                timestamp = float(measurement.image_time) if measurement is not None else float(self.state.last_update_time or 0.0)
                self._global_map.append_points(pts_sel.tolist(), colors_arr.tolist(), timestamp)
            except Exception as exc:
                rospy.logwarn("r3live_py_vio: GlobalMap append failed: %s", exc)
        for pid, pos, color in zip(ids_sel, pts_sel, colors_arr):
            rgb = np.clip(color.reshape(-1), 0.0, 255.0)
            entry = self._offline_pts.get(int(pid))
            if entry is None:
                self._offline_pts[int(pid)] = {
                    "pos": pos.astype(np.float64),
                    "color": rgb.astype(np.float64),
                    "views": 1,
                }
            else:
                entry["pos"] = pos.astype(np.float64)
                entry["color"] = rgb.astype(np.float64)
                entry["views"] += 1

        try:
            self.est.update_photometric_map(ids_sel.astype(np.int64), colors_arr.astype(np.float64))
        except Exception:
            pass

    def _export_offline_map(self) -> None:
        if self._global_map is not None:
            try:
                points, colors, views = self._global_map.export_arrays(min_views=0)
                rospy.loginfo(
                    "r3live_py_vio: exporting GlobalMap points=%d", points.shape[0]
                )
                self._global_map.save_pcd(self._rgb_pts_path, min_views=3)
                with open(self._offline_map_path, "wb") as fp:
                    np.savez(fp, points=points, colors=colors, views=views)
                rospy.loginfo("r3live_py_vio: offline map saved → %s", self._offline_map_path)
                return
            except Exception as exc:
                rospy.logwarn("r3live_py_vio: GlobalMap export failed: %s", exc)

        if not self._offline_pts:
            return
        points = np.array([data["pos"] for data in self._offline_pts.values()], dtype=np.float64)
        colors = np.array([data["color"] for data in self._offline_pts.values()], dtype=np.float64)
        views = np.array([data["views"] for data in self._offline_pts.values()], dtype=np.int32)
        rospy.loginfo(
            "r3live_py_vio: exporting fallback offline map points=%d to %s",
            points.shape[0],
            self._offline_map_path,
        )
        try:
            self._write_pcd(self._rgb_pts_path, points, colors)
        except Exception as exc:
            rospy.logwarn("r3live_py_vio: failed to write rgb_pt.pcd: %s", exc)
        try:
            with open(self._offline_map_path, "wb") as fp:
                np.savez(fp, points=points, colors=colors, views=views)
            rospy.loginfo("r3live_py_vio: offline map saved → %s", self._offline_map_path)
        except Exception as exc:
            rospy.logwarn("r3live_py_vio: failed to write test.r3live: %s", exc)

    @staticmethod
    def _write_pcd(path: str, points: np.ndarray, colors: np.ndarray) -> None:
        import struct

        n = points.shape[0]
        header = (
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z rgb\n"
            "SIZE 4 4 4 4\n"
            "TYPE F F F F\n"
            "COUNT 1 1 1 1\n"
            f"WIDTH {n}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {n}\n"
            "DATA binary\n"
        )
        with open(path, "wb") as fp:
            fp.write(header.encode("ascii"))
            for pos, col in zip(points, colors):
                x, y, z = pos.astype(np.float32)
                r, g, b = np.clip(col, 0.0, 255.0).astype(np.uint8)
                rgb_uint = (int(r) << 16) | (int(g) << 8) | int(b)
                rgb_float = struct.unpack("<f", struct.pack("<I", rgb_uint))[0]
                fp.write(struct.pack("<ffff", x, y, z, rgb_float))

    def _associate_tracks_with_map(self, tracks, state: State):
        with self.map_lock:
            map_pts = None if self.map_points is None else self.map_points.copy()

        if map_pts is None or map_pts.size == 0:
            if self._photo_map_points is not None:
                map_pts = self._photo_map_points
                if map_pts.shape[0] > self.max_assoc_points:
                    choice = np.random.choice(map_pts.shape[0], self.max_assoc_points, replace=False)
                    map_pts = map_pts[choice]
            else:
                fetched = self.est.get_current_map_points()
                if fetched:
                    map_pts = np.asarray([[p.x, p.y, p.z] for p in fetched], dtype=np.float64)
                else:
                    return tracks
        else:
            map_pts = map_pts.astype(np.float64, copy=False)

        ids = tracks.ids
        pts_prev = tracks.pts_prev
        pts_curr = tracks.pts_curr
        vel = tracks.vel
        valid = tracks.valid_mask

        fx, fy, cx, cy = state.cam_intrinsic
        rot_imu = state.rot_end
        pos_imu = state.pos_end
        rot_ext = state.rot_ext_i2c
        pos_ext = state.pos_ext_i2c

        rot_c2w = rot_imu @ rot_ext
        t_c2w = rot_imu @ pos_ext + pos_imu

        dirs = np.empty((pts_curr.shape[0], 3), dtype=np.float64)
        dirs[:, 0] = (pts_curr[:, 0] - cx) / fx
        dirs[:, 1] = (pts_curr[:, 1] - cy) / fy
        dirs[:, 2] = 1.0
        dirs_cam = dirs / np.linalg.norm(dirs, axis=1, keepdims=True)
        dirs_world = (rot_c2w @ dirs_cam.T).T
        dirs_world /= np.linalg.norm(dirs_world, axis=1, keepdims=True)

        origin = t_c2w.reshape(1, 3)
        vec = map_pts - origin
        proj = vec @ dirs_world.T
        best_idx = np.full(dirs_world.shape[0], -1, dtype=np.int32)
        best_dist = np.full(dirs_world.shape[0], np.inf, dtype=np.float64)

        for i in range(dirs_world.shape[0]):
            depth = proj[:, i]
            mask = (depth >= self.min_assoc_depth) & (depth <= self.max_assoc_depth)
            if not np.any(mask):
                mask = depth > 0.0
                if not np.any(mask):
                    continue
            pts_sel = map_pts[mask]
            depth_sel = depth[mask]
            closest = origin + depth_sel[:, None] * dirs_world[i]
            delta = pts_sel - closest
            perp = np.linalg.norm(delta, axis=1)
            j = np.argmin(perp)
            if perp[j] <= self.max_assoc_perp:
                best_idx[i] = np.where(mask)[0][j]
                best_dist[i] = perp[j]
            elif perp[j] < best_dist[i]:
                best_idx[i] = np.where(mask)[0][j]
                best_dist[i] = perp[j]

        new_world = np.zeros((dirs_world.shape[0], 3), dtype=np.float64)
        new_valid = valid.copy() if valid is not None else np.ones(dirs_world.shape[0], dtype=bool)
        for i, idx in enumerate(best_idx):
            if idx >= 0:
                new_world[i] = map_pts[idx]
            else:
                depth_candidates = proj[:, i]
                depth_candidates = depth_candidates[depth_candidates > self.min_assoc_depth]
                if depth_candidates.size:
                    depth_guess = float(np.median(depth_candidates))
                else:
                    depth_guess = max(self.min_assoc_depth, 5.0)
                new_world[i] = origin + depth_guess * dirs_world[i]
                new_valid[i] = True

        return Tracks(
            ids=ids,
            pts_prev=pts_prev,
            pts_curr=pts_curr,
            vel=vel,
            valid_mask=new_valid,
            pts_world=new_world,
        )

    def _build_photometric_measurement(
        self,
        tracks: Tracks,
        img_float: np.ndarray,
        grad_x: np.ndarray,
        grad_y: np.ndarray,
        image_time: float,
    ) -> PhotometricMeasurement | None:
        if tracks.pts_world is None:
            return None
        pts_world = np.asarray(tracks.pts_world, dtype=np.float64)
        if pts_world.ndim != 2 or pts_world.shape[1] != 3:
            return None

        ids = np.asarray(tracks.ids)
        uv_curr = np.asarray(tracks.pts_curr, dtype=np.float64)
        vel = np.asarray(tracks.vel, dtype=np.float64)
        valid = np.asarray(tracks.valid_mask) if tracks.valid_mask is not None else None

        h, w, _ = img_float.shape
        tracks_out: list[PhotometricTrack] = []
        known_colors = None
        if ids.size and hasattr(self.est, "get_photometric_map_colors"):
            known_colors = self.est.get_photometric_map_colors(ids)
            if known_colors is not None and known_colors.shape[0] != ids.shape[0]:
                known_colors = None
        map_ids: list[int] = []
        map_colors: list[np.ndarray] = []

        for idx in range(uv_curr.shape[0]):
            if valid is not None and not bool(valid[idx]):
                continue

            u, v = uv_curr[idx]
            if u < 0.5 or v < 0.5 or u >= w - 0.5 or v >= h - 0.5:
                continue

            rgb_obs = self._bilinear_sample(img_float, u, v)
            rgb_dx = self._bilinear_sample(grad_x, u, v)
            rgb_dy = self._bilinear_sample(grad_y, u, v)

            rgb_map = None
            if self._photo_map_points is not None:
                candidate = self._lookup_photo_color(pts_world[idx])
                if candidate is not None and np.all(np.isfinite(candidate)):
                    rgb_map = np.asarray(candidate, dtype=np.float64)
            if rgb_map is None and known_colors is not None:
                candidate = np.asarray(known_colors[idx], dtype=np.float64)
                if np.all(np.isfinite(candidate)):
                    rgb_map = candidate
            if rgb_map is None:
                rgb_map = rgb_obs.copy()

            track = PhotometricTrack(
                id=int(ids[idx]) if ids.size > idx else idx,
                pt_world=pts_world[idx],
                uv=uv_curr[idx],
                velocity=vel[idx] if vel.size else np.zeros(2, dtype=np.float64),
                rgb_map=np.asarray(rgb_map, dtype=np.float64),
                rgb_obs=rgb_obs,
                rgb_obs_dx=rgb_dx,
                rgb_obs_dy=rgb_dy,
                rgb_cov=self.photometric_cov.copy(),
            )
            tracks_out.append(track)
            map_ids.append(track.id)
            map_colors.append(np.asarray(track.rgb_map, dtype=np.float64))

        if not tracks_out:
            return None
        if getattr(self, "photo_debug", False):
            rospy.logwarn("photometric tracks_out = %d", len(tracks_out))

        dump_path_str = getattr(self, "photo_dump_path", "")
        if not dump_path_str and getattr(self, "photo_dump_once", False):
            dump_path_str = "/tmp/photometric_measurement.pkl"
        should_dump = bool(dump_path_str)
        if getattr(self, "photo_dump_once", False) and self._photo_dumped:
            should_dump = False
        if should_dump:
            try:
                import pickle, pathlib, time as _time
                dump_path = pathlib.Path(os.path.expanduser(os.path.expandvars(str(dump_path_str))))
                if dump_path.parent and not dump_path.parent.exists():
                    dump_path.parent.mkdir(parents=True, exist_ok=True)
                pickle.dump({"tracks": tracks_out, "image_time": float(image_time)}, dump_path.open("wb"))
                self._photo_dumped = True
                rospy.logwarn("photometric measurement dumped to %s (t=%.3f)", dump_path, float(_time.time()))
            except Exception as exc:
                rospy.logwarn("photometric dump failed: %s", exc)

        if map_ids and hasattr(self.est, "update_photometric_map"):
            try:
                self.est.update_photometric_map(
                    np.asarray(map_ids, dtype=np.int64),
                    np.asarray(map_colors, dtype=np.float64),
                )
            except Exception:
                pass
        return PhotometricMeasurement(tracks=tracks_out, image_time=float(image_time))

    @staticmethod
    def _bilinear_sample(arr: np.ndarray, u: float, v: float) -> np.ndarray:
        if arr.ndim < 2:
            return np.asarray(arr, dtype=np.float64)
        h, w = arr.shape[:2]
        if h == 0 or w == 0:
            return np.zeros(arr.shape[2] if arr.ndim > 2 else 1, dtype=np.float64)

        u = float(np.clip(u, 0.0, w - 1.0))
        v = float(np.clip(v, 0.0, h - 1.0))

        x0 = int(np.floor(u))
        y0 = int(np.floor(v))
        x1 = min(x0 + 1, w - 1)
        y1 = min(y0 + 1, h - 1)
        du = u - x0
        dv = v - y0
        if x1 == x0:
            du = 0.0
        if y1 == y0:
            dv = 0.0

        top = (1.0 - du) * arr[y0, x0] + du * arr[y0, x1]
        bottom = (1.0 - du) * arr[y1, x0] + du * arr[y1, x1]
        value = (1.0 - dv) * top + dv * bottom
        return np.asarray(value, dtype=np.float64)


def main():
    rospy.init_node("r3live_py_vio")
    node = VioNode()
    node.spin()


if __name__ == "__main__":
    main()
