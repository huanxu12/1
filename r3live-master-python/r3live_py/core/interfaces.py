from __future__ import annotations
from abc import ABC, abstractmethod
from typing import List, Optional, Protocol
from .types import (
     ImuSample,
     LidarPoint,
     LidarFrame,
     ImageFrame,
     Tracks,
     State,
)


class StateEstimator(ABC):
    """状态估计器接口（可被经典 ESIKF 或 Transformer++ MoE 实现替换）。"""

    @abstractmethod
    def initialize(self, params: dict, init_state: State) -> None:
        ...

    @abstractmethod
    def predict(self, state: State, imu_seq: List[ImuSample], t_end: float) -> State:
        """将状态预积分/传播至 t_end。"""
        ...

    @abstractmethod
    def update_with_lidar(self, state: State, lidar_frame: LidarFrame) -> State:
        """用 LiDAR 帧进行更新。"""
        ...

    @abstractmethod
    def update_with_vision(
        self,
        state: State,
        tracks: Tracks,
        image_frame: ImageFrame,
    ) -> State:
        """用视觉观测进行更新（重投影 ESIKF）。"""
        ...


class VisualFrontend(ABC):
    """视觉前端（特征/光流）。"""

    @abstractmethod
    def track(self, prev_img, curr_img, prev_pts_or_map) -> Tracks:
        ...


class MapBackend(ABC):
    """地图后端（若需要额外封装，可在此定义统一接口）。"""

    @abstractmethod
    def build(self, points: List[LidarPoint]) -> None:
        ...

    @abstractmethod
    def add(self, points: List[LidarPoint]) -> None:
        ...


class PhotometricCost(ABC):
    """光度约束接口（可选，后续实现）。"""

    @abstractmethod
    def evaluate(self, image_frame: ImageFrame, tracks: Tracks) -> None:
        ...

