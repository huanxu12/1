from __future__ import annotations

from typing import Iterable, List

import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs import point_cloud2 as pc2
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Header

from ..core.types import ImuSample

_bridge = CvBridge()


def imu_msg_to_sample(msg: Imu) -> ImuSample:
    a = msg.linear_acceleration
    g = msg.angular_velocity
    return ImuSample(
        t=msg.header.stamp.to_sec(),
        ax=a.x,
        ay=a.y,
        az=a.z,
        gx=g.x,
        gy=g.y,
        gz=g.z,
    )


def pointcloud2_to_numpy(msg: PointCloud2) -> np.ndarray:
    """Convert PointCloud2 to (N, 5) array of x, y, z, intensity, curvature."""
    field_names = [f.name for f in msg.fields]
    idx_i = field_names.index("intensity") if "intensity" in field_names else None
    idx_c = field_names.index("curvature") if "curvature" in field_names else None
    xs: List[tuple[float, float, float, float, float]] = []
    for p in pc2.read_points(msg, field_names=None, skip_nans=True):
        intensity = float(p[idx_i]) if idx_i is not None else 0.0
        curvature = float(p[idx_c]) if idx_c is not None else 0.0
        xs.append((float(p[0]), float(p[1]), float(p[2]), intensity, curvature))
    if not xs:
        return np.zeros((0, 5), dtype=np.float64)
    return np.asarray(xs, dtype=np.float64)


def image_msg_to_cv2(msg) -> np.ndarray:
    return _bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")


def _iter_points(points: Iterable) -> Iterable[tuple[float, float, float, float, float]]:
    for p in points:
        yield (float(p.x), float(p.y), float(p.z), float(p.intensity), float(p.curvature))


def lidar_points_to_pointcloud2(points: Iterable, frame_id: str, stamp: float) -> PointCloud2:
    header = Header(frame_id=frame_id, stamp=rospy.Time.from_sec(stamp))
    fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(name="curvature", offset=16, datatype=PointField.FLOAT32, count=1),
    ]
    tuples = list(_iter_points(points))  # create_cloud 需要可计算长度的序列
    return pc2.create_cloud(header, fields, tuples)
