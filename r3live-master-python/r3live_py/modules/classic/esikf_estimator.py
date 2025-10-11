from __future__ import annotations
from typing import List, Optional
import numpy as np

from ...core.interfaces import StateEstimator
from ...core.types import (
    ImuSample,
    LidarFrame,
    ImageFrame,
    Tracks,
    PhotometricMeasurement,
    PhotometricTrack,
    State,
)

import r3live_core


class Estimator(StateEstimator):
    """经典 ESIKF 实现（Python 壳）。核心算子由 r3live_core 暴露。"""

    def __init__(self) -> None:
        self._lio_handle: Optional[r3live_core.LioHandle] = None
        self._params: dict = {}
        self._pending_imu_seq: List[ImuSample] = []
        self._last_predict_t: Optional[float] = None
        self._imu_proc = r3live_core.ImuProcess()
        self._photometric_fn = getattr(r3live_core, "vio_photometric_step", None)
        self._photometric_handle: Optional[r3live_core.PhotometricHandle] = None
        self._vio_params: Optional[r3live_core.VioParams] = None
        self._iteration_states: List[State] = []

    def initialize(self, params: dict, init_state: State) -> None:
        self._params = params
        lio_params = params.get("lio_params")
        if lio_params is not None:
            if not isinstance(lio_params, r3live_core.LioParams):
                raise ValueError("lio_params 需为 r3live_core.LioParams")
            state29 = self._to_state29(init_state)
            self._lio_handle = r3live_core.initialize_lio(lio_params, state29)
        vio_params = params.get("vio_params")
        if isinstance(vio_params, r3live_core.VioParams):
            self._vio_params = vio_params
            self._ensure_photometric_handle(vio_params)

    def predict(self, state: State, imu_seq: List[ImuSample], t_end: float) -> State:
        self._pending_imu_seq = imu_seq
        self._last_predict_t = t_end
        if not imu_seq:
            return state
        state29 = self._to_state29(state)
        imu_pods = [self._imu_to_core(sample) for sample in imu_seq]

        base_time = state.last_update_time if state.last_update_time is not None else None
        if base_time is None or base_time <= 0.0:
            base_time = float(imu_seq[0].t)
        state29.last_update_time = float(base_time)

        imu_end_time = float(imu_seq[-1].t)
        end_pose_dt = float(t_end - imu_end_time)
        if end_pose_dt < 0.0:
            end_pose_dt = 0.0

        propagated = self._imu_proc.imu_preintegration(state29, imu_pods, end_pose_dt)
        out = self._from_state29(propagated)
        out.last_update_time = float(t_end)
        return out

    def update_with_lidar(self, state: State, lidar_frame: LidarFrame) -> State:
        if self._lio_handle is None:
            raise RuntimeError("LIO 句柄未初始化")
        imu_vec = [self._imu_to_core(sample) for sample in self._pending_imu_seq]
        lidar_pts = self._lidar_points_from_frame(lidar_frame)
        out_state = r3live_core.process_lio_frame(
            self._lio_handle,
            lidar_pts,
            imu_vec,
            float(lidar_frame.t_begin),
            float(lidar_frame.t_end),
        )
        self._pending_imu_seq = []
        raw_iterations = []
        try:
            raw_iterations = self._lio_handle.consume_iteration_states()
        except AttributeError:
            raw_iterations = []
        self._iteration_states = [self._from_state29(state29) for state29 in raw_iterations]
        updated = self._from_state29(out_state)
        updated.last_update_time = float(lidar_frame.t_end)
        return updated

    def consume_iteration_states(self) -> List[State]:
        states = self._iteration_states
        self._iteration_states = []
        return states

    def update_with_vision(self, state: State, tracks: Tracks, image_frame: ImageFrame) -> State:
        vio_params = self._params.get("vio_params")
        if vio_params is None or not isinstance(vio_params, r3live_core.VioParams):
            return state
        if not hasattr(r3live_core, "vio_esikf_step_cpp"):
            return state
        state29 = self._to_state29(state)
        measurement = self._tracks_to_measurement(tracks, image_frame)
        out_state = r3live_core.vio_esikf_step_cpp(state29, measurement, vio_params)
        updated = self._from_state29(out_state)
        updated.last_update_time = float(image_frame.t)
        return updated

    def update_with_photometric(self, state: State, measurement: Optional[PhotometricMeasurement]) -> State:
        if measurement is None or measurement.tracks is None:
            return state
        if not measurement.tracks:
            return state
        vio_params = self._vio_params or self._params.get("vio_params")
        if vio_params is None or not isinstance(vio_params, r3live_core.VioParams):
            return state

        handle = self._ensure_photometric_handle(vio_params)
        if handle is None and self._photometric_fn is None:
            return state

        try:
            core_meas = self._photometric_to_core(measurement)
        except ValueError:
            return state

        state29 = self._to_state29(state)
        try:
            if handle is not None:
                out_state = handle.run(state29, core_meas)
            else:
                out_state = self._photometric_fn(state29, core_meas, vio_params)
        except RuntimeError as exc:
            print(f"[r3live_py] Photometric update unavailable: {exc}")
            return state

        updated = self._from_state29(out_state)
        updated.last_update_time = float(measurement.image_time)
        return updated

    def get_current_map_points(self) -> List[r3live_core.LidarPoint]:
        if self._lio_handle is None:
            return []
        return list(self._lio_handle.dump_current_map())

    # ------------------------------------------------------------------
    @staticmethod
    def _imu_to_core(sample: ImuSample) -> r3live_core.ImuSample:
        return r3live_core.ImuSample(
            float(sample.t),
            float(sample.ax),
            float(sample.ay),
            float(sample.az),
            float(sample.gx),
            float(sample.gy),
            float(sample.gz),
        )

    @staticmethod
    def _lidar_points_from_frame(frame: LidarFrame) -> List[r3live_core.LidarPoint]:
        arr = np.asarray(frame.points, dtype=np.float64)
        if arr.ndim != 2 or arr.shape[1] != 5:
            raise ValueError("LidarFrame.points 需为 (N,5)")
        return [
            r3live_core.LidarPoint(float(p[0]), float(p[1]), float(p[2]), float(p[3]), float(p[4]))
            for p in arr
        ]

    @staticmethod
    def _to_state29(state: State) -> r3live_core.State29:
        core = r3live_core.State29()
        core.rot_end = np.asarray(state.rot_end, dtype=np.float64)
        core.pos_end = np.asarray(state.pos_end, dtype=np.float64)
        core.vel_end = np.asarray(state.vel_end, dtype=np.float64)
        core.bias_g = np.asarray(state.bias_g, dtype=np.float64)
        core.bias_a = np.asarray(state.bias_a, dtype=np.float64)
        core.gravity = np.asarray(state.gravity, dtype=np.float64)
        core.rot_ext_i2c = np.asarray(state.rot_ext_i2c, dtype=np.float64)
        core.pos_ext_i2c = np.asarray(state.pos_ext_i2c, dtype=np.float64)
        core.td_ext_i2c_delta = float(state.td_ext_i2c_delta)
        core.cam_intrinsic = np.asarray(state.cam_intrinsic, dtype=np.float64)
        core.cov = np.asarray(state.cov, dtype=np.float64)
        core.last_update_time = float(state.last_update_time)
        core.td_ext_i2c = float(state.td_ext_i2c)
        return core

    @staticmethod
    def _from_state29(state29: r3live_core.State29) -> State:
        return State(
            rot_end=np.asarray(state29.rot_end, dtype=np.float64),
            pos_end=np.asarray(state29.pos_end, dtype=np.float64),
            vel_end=np.asarray(state29.vel_end, dtype=np.float64),
            bias_g=np.asarray(state29.bias_g, dtype=np.float64),
            bias_a=np.asarray(state29.bias_a, dtype=np.float64),
            gravity=np.asarray(state29.gravity, dtype=np.float64),
            rot_ext_i2c=np.asarray(state29.rot_ext_i2c, dtype=np.float64),
            pos_ext_i2c=np.asarray(state29.pos_ext_i2c, dtype=np.float64),
            td_ext_i2c_delta=float(state29.td_ext_i2c_delta),
            cam_intrinsic=np.asarray(state29.cam_intrinsic, dtype=np.float64),
            cov=np.asarray(state29.cov, dtype=np.float64),
            last_update_time=float(state29.last_update_time),
            td_ext_i2c=float(state29.td_ext_i2c),
        )

    @staticmethod
    def _photometric_to_core(measurement: PhotometricMeasurement) -> r3live_core.PhotometricMeasurement:
        if not isinstance(measurement, PhotometricMeasurement):
            raise ValueError("measurement 需为 PhotometricMeasurement")
        core_meas = r3live_core.PhotometricMeasurement()
        core_meas.image_time = float(measurement.image_time)
        core_tracks: List[r3live_core.PhotometricTrack] = []
        for track in measurement.tracks:
            if not isinstance(track, PhotometricTrack):
                continue
            core_track = r3live_core.PhotometricTrack()
            core_track.id = int(track.id)
            core_track.pt_world = np.asarray(track.pt_world, dtype=np.float64)
            core_track.uv = np.asarray(track.uv, dtype=np.float64)
            core_track.velocity = np.asarray(track.velocity, dtype=np.float64)
            core_track.rgb_map = np.asarray(track.rgb_map, dtype=np.float64)
            core_track.rgb_obs = np.asarray(track.rgb_obs, dtype=np.float64)
            core_track.rgb_obs_dx = np.asarray(track.rgb_obs_dx, dtype=np.float64)
            core_track.rgb_obs_dy = np.asarray(track.rgb_obs_dy, dtype=np.float64)
            core_track.rgb_cov = np.asarray(track.rgb_cov, dtype=np.float64)
            core_track.valid = bool(track.valid)
            core_tracks.append(core_track)
        core_meas.tracks = core_tracks
        return core_meas

    def _ensure_photometric_handle(
        self, params: Optional[r3live_core.VioParams]
    ) -> Optional[r3live_core.PhotometricHandle]:
        if params is None or not isinstance(params, r3live_core.VioParams):
            return None
        if not hasattr(r3live_core, "PhotometricHandle"):
            return None
        if self._photometric_handle is None:
            self._photometric_handle = r3live_core.PhotometricHandle(params)
        else:
            self._photometric_handle.update_params(params)
        return self._photometric_handle

    def photometric_handle(self) -> Optional[r3live_core.PhotometricHandle]:
        return self._ensure_photometric_handle(self._vio_params or self._params.get("vio_params"))

    def get_photometric_map_colors(self, ids: np.ndarray) -> Optional[np.ndarray]:
        if ids.size == 0:
            return None
        handle = self.photometric_handle()
        if handle is None:
            return None
        colors = handle.get_map_colors([int(i) for i in ids.tolist()])
        if not colors:
            return None
        return np.asarray(colors, dtype=np.float64)

    def update_photometric_map(self, ids: np.ndarray, colors: np.ndarray) -> None:
        if ids.size == 0 or colors.size == 0:
            return
        handle = self.photometric_handle()
        if handle is None:
            return
        handle.set_map_colors(
            [int(i) for i in ids.tolist()],
            [np.asarray(c, dtype=np.float64) for c in colors],
        )

    @staticmethod
    def _tracks_to_measurement(tracks: Tracks, image_frame: ImageFrame) -> r3live_core.VioMeasurement:
        measurement = r3live_core.VioMeasurement()
        measurement.image = r3live_core.ImageFrameLite()
        measurement.image.t = float(image_frame.t)
        ids = np.asarray(tracks.ids)
        prev = np.asarray(tracks.pts_prev)
        curr = np.asarray(tracks.pts_curr)
        vel = np.asarray(tracks.vel)
        valid = np.asarray(tracks.valid_mask) if tracks.valid_mask is not None else None
        world = np.asarray(tracks.pts_world) if tracks.pts_world is not None else None
        track_list: List[r3live_core.Track2D] = []
        for i in range(prev.shape[0]):
            if valid is not None and not bool(valid[i]):
                continue
            t2d = r3live_core.Track2D()
            t2d.id = int(ids[i]) if ids.shape[0] > i else i
            t2d.uv_prev = np.asarray(prev[i], dtype=np.float64)
            t2d.uv_curr = np.asarray(curr[i], dtype=np.float64)
            if vel.size:
                t2d.velocity = np.asarray(vel[i], dtype=np.float64)
            t2d.valid = True
            if world is not None and world.shape[0] > i:
                t2d.has_world_point = True
                t2d.pt_world = np.asarray(world[i], dtype=np.float64)
            track_list.append(t2d)
        measurement.tracks = track_list
        return measurement
