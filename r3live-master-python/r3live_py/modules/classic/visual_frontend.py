from __future__ import annotations
import numpy as np
import cv2
from ...core.interfaces import VisualFrontend
from ...core.types import Tracks


class LKVisualFrontend(VisualFrontend):
    """基于 OpenCV LK 光流的视觉前端，并在特征不足时自动补点。"""

    def __init__(
        self,
        win_size: int = 21,
        max_level: int = 3,
        max_corners: int = 1200,
        min_corners: int = 400,
        quality_level: float = 0.01,
        min_distance: float = 8.0,
    ) -> None:
        self._win_size = win_size
        self._max_level = max_level
        self._max_corners = max_corners
        self._min_corners = min_corners
        self._quality_level = quality_level
        self._min_distance = min_distance
        self._camera_K: np.ndarray | None = None
        self._camera_dist: np.ndarray | None = None
        self._next_track_id: int = 0

    def configure_camera(self, K: np.ndarray | None, dist: np.ndarray | None) -> None:
        self._camera_K = None if K is None else np.asarray(K, dtype=np.float64)
        self._camera_dist = None if dist is None else np.asarray(dist, dtype=np.float64)

    def _prepare_image(self, img: np.ndarray) -> np.ndarray:
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if self._camera_K is not None and self._camera_dist is not None:
            gray = cv2.undistort(gray, self._camera_K, self._camera_dist)
        return gray

    def _detect_corners(self, gray: np.ndarray, existing: np.ndarray | None = None) -> np.ndarray:
        corners = cv2.goodFeaturesToTrack(
            gray,
            self._max_corners,
            self._quality_level,
            self._min_distance,
        )
        if corners is None:
            return np.zeros((0, 2), np.float32)
        pts = corners.reshape(-1, 2).astype(np.float32)
        if existing is None or existing.size == 0:
            return pts
        existing = existing.reshape(-1, 2)
        keep_mask = []
        for pt in pts:
            if np.linalg.norm(existing - pt, axis=1).min(initial=np.inf) > self._min_distance:
                keep_mask.append(True)
            else:
                keep_mask.append(False)
        return pts[np.asarray(keep_mask, dtype=bool)]

    def track(
        self,
        prev_img: np.ndarray,
        curr_img: np.ndarray,
        prev_pts_or_map,
        prev_ids: np.ndarray | None = None,
    ) -> Tracks:
        prev_gray = self._prepare_image(prev_img)
        curr_gray = self._prepare_image(curr_img)

        if isinstance(prev_pts_or_map, np.ndarray):
            prev_pts = prev_pts_or_map.reshape(-1, 2).astype(np.float32)
            ids = prev_ids.astype(np.int32) if prev_ids is not None else np.arange(prev_pts.shape[0], dtype=np.int32)
        else:
            prev_pts = np.zeros((0, 2), dtype=np.float32)
            ids = np.zeros((0,), dtype=np.int32)

        if ids.size:
            self._next_track_id = max(self._next_track_id, int(ids.max()) + 1)

        if prev_pts.shape[0] < self._min_corners:
            extra = self._detect_corners(prev_gray, prev_pts)
            if extra.size:
                new_ids = np.arange(self._next_track_id, self._next_track_id + extra.shape[0], dtype=np.int32)
                self._next_track_id += extra.shape[0]
                prev_pts = np.vstack([prev_pts, extra]) if prev_pts.size else extra
                ids = np.concatenate([ids, new_ids]) if ids.size else new_ids

        if prev_pts.size == 0:
            return Tracks(
                ids=np.zeros((0,), np.int32),
                pts_prev=np.zeros((0, 2), np.float32),
                pts_curr=np.zeros((0, 2), np.float32),
                vel=np.zeros((0, 2), np.float32),
                valid_mask=np.zeros((0,), bool),
                pts_world=None,
            )

        next_pts, st, err = cv2.calcOpticalFlowPyrLK(
            prev_gray,
            curr_gray,
            prev_pts.reshape(-1, 1, 2),
            None,
            winSize=(self._win_size, self._win_size),
            maxLevel=self._max_level,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01),
        )
        st = st.reshape(-1).astype(bool)
        pts_prev_v = prev_pts.reshape(-1, 2)[st]
        pts_curr_v = next_pts.reshape(-1, 2)[st]
        vel = pts_curr_v - pts_prev_v
        ids_v = ids[st]

        if pts_prev_v.size == 0:
            return Tracks(
                ids=np.zeros((0,), np.int32),
                pts_prev=np.zeros((0, 2), np.float32),
                pts_curr=np.zeros((0, 2), np.float32),
                vel=np.zeros((0, 2), np.float32),
                valid_mask=np.zeros((0,), bool),
                pts_world=None,
            )

        return Tracks(
            ids=ids_v,
            pts_prev=pts_prev_v.astype(np.float32),
            pts_curr=pts_curr_v.astype(np.float32),
            vel=vel.astype(np.float32),
            valid_mask=np.ones(ids_v.shape[0], dtype=bool),
            pts_world=None,
        )
