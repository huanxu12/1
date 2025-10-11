#!/usr/bin/env python3
from __future__ import annotations
import copy
import os
import threading
import time
from collections import deque
from typing import Deque, List
import numpy as np
import rospy
from sensor_msgs.msg import Imu, PointCloud2
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

from ..utils.ros_numpy_bridge import (
    imu_msg_to_sample,
    pointcloud2_to_numpy,
    lidar_points_to_pointcloud2,
)
from ..utils.params import load_yaml_params, map_to_lio_params, make_initial_state
from ..utils.logger import LioStateLogger
from ..modules.classic.esikf_estimator import Estimator
from ..core.types import ImuSample, LidarFrame, State


def _rot_to_quat(R):
    """SO(3) -> quaternion (w, x, y, z)."""
    R = np.asarray(R, dtype=np.float64)
    tr = np.trace(R)
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    else:
        if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            qw = (R[2, 1] - R[1, 2]) / s
            qx = 0.25 * s
            qy = (R[0, 1] + R[1, 0]) / s
            qz = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            qw = (R[0, 2] - R[2, 0]) / s
            qx = (R[0, 1] + R[1, 0]) / s
            qy = 0.25 * s
            qz = (R[1, 2] + R[2, 1]) / s
        else:
            s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
            qw = (R[1, 0] - R[0, 1]) / s
            qx = (R[0, 2] + R[2, 0]) / s
            qy = (R[1, 2] + R[2, 1]) / s
            qz = 0.25 * s
    return np.array([qw, qx, qy, qz], dtype=np.float64)


class MappingNode:
    def __init__(self):
        self.imu_buf: Deque[ImuSample] = deque()
        self.cloud_buf: Deque[PointCloud2] = deque()
        self.lock = threading.Lock()
        self.first_imu_time: float | None = None
        self._init_state_logged = False

        config_path = rospy.get_param("~config_file", rospy.search_param("r3live_config.yaml") or "")
        if not config_path:
            rospy.logwarn("未指定 config_file，节点将使用默认参数")
            cfg: dict = {}
        else:
            cfg = load_yaml_params(config_path)

        lio_params = map_to_lio_params(cfg)
        init_state = make_initial_state(cfg)
        self.est = Estimator()
        self.est.initialize({"lio_params": lio_params}, init_state)
        self.state = init_state
        self._initial_state = copy.deepcopy(init_state)
        self._frame_count = 0
        self.lidar_time_delay = float(getattr(lio_params, "lidar_time_delay", 0.0))
        self.publish_feature_map = bool(getattr(lio_params, "publish_feature_map", False))
        self._log_lines = 0
        self.record_offline_map = bool(rospy.get_param("~record_offline_map", False))

        imu_topic = rospy.get_param("~imu_topic", "/livox/imu")
        cloud_topic = rospy.get_param("~cloud_topic", "/laser_cloud_flat")
        self.sub_imu = rospy.Subscriber(imu_topic, Imu, self.cb_imu, queue_size=20000)
        self.sub_cloud = rospy.Subscriber(cloud_topic, PointCloud2, self.cb_cloud, queue_size=100)

        self.pub_odom = rospy.Publisher("/aft_mapped_to_init", Odometry, queue_size=10)
        self.pub_path = rospy.Publisher("/path", Path, queue_size=10)
        self.pub_map = rospy.Publisher("/Laser_map", PointCloud2, queue_size=1)
        self.world_frame = rospy.get_param("~world_frame", "world")
        self.path_msg = Path()
        self.path_msg.header.frame_id = self.world_frame
        self._last_imu_stamp: float | None = None

        self.map_frame = rospy.get_param("~map_frame", "world")
        self.map_publish_step = max(1, int(rospy.get_param("~map_publish_step", 1)))

        log_dir_param = rospy.get_param("~log_dir", rospy.get_param("~map_output_dir", "output"))
        log_dir = os.path.expandvars(os.path.expanduser(str(log_dir_param)))
        if not os.path.isabs(log_dir):
            log_dir = os.path.abspath(log_dir)

        default_log_path = os.path.join(log_dir, "lic_lio.log")
        log_path_param = rospy.get_param("~lio_log_path", default_log_path)
        log_path_expanded = os.path.expandvars(os.path.expanduser(str(log_path_param)))
        if os.path.isabs(log_path_expanded):
            log_path = log_path_expanded
        else:
            log_path = os.path.join(log_dir, log_path_expanded)

        rospy.loginfo("r3live_py_mapping: 日志目录 %s, 文件 %s", log_dir, log_path)
        self.lio_logger = LioStateLogger(log_path)
        self._lio_costtime_fp = open(os.path.join(log_dir, "lic_lio_costtime.log"), "w", encoding="utf-8")
        self._offline_map_path = os.path.join(log_dir, "test.r3live")
        self._rgb_pts_path = os.path.join(log_dir, "rgb_pt.pcd")
        rospy.on_shutdown(self._cleanup)

    def cb_imu(self, msg: Imu):
        if self._last_imu_stamp is not None:
            dt = msg.header.stamp.to_sec() - self._last_imu_stamp
            rospy.loginfo("[imu-check] imu dt=%.6f", dt)
        self._last_imu_stamp = msg.header.stamp.to_sec()
        sample = imu_msg_to_sample(msg)
        with self.lock:
            self.imu_buf.append(sample)
            if self.first_imu_time is None:
                self.first_imu_time = float(sample.t)
                rospy.loginfo("r3live_py_mapping: first_imu_time=%.6f", self.first_imu_time)
                self._initial_state.last_update_time = self.first_imu_time
                self.state = copy.deepcopy(self._initial_state)
                self._log_initial_state()
                rospy.loginfo(
                    "[init] bias_g=%s bias_a=%s gravity=%s",
                    self.state.bias_g,
                    self.state.bias_a,
                    self.state.gravity,
                )

    def cb_cloud(self, msg: PointCloud2):
        with self.lock:
            self.cloud_buf.append(msg)

    def spin(self):
        rate = rospy.Rate(100)
        while not rospy.is_shutdown():
            with self.lock:
                cloud_msg = self.cloud_buf.popleft() if self.cloud_buf else None

            if cloud_msg is None:
                rate.sleep()
                continue

            if not self._init_state_logged:
                rospy.loginfo(
                    "r3live_py_mapping: init state pos=%s vel=%s",
                    self.state.pos_end,
                    self.state.vel_end,
                )
                self._init_state_logged = True

            frame_start = time.perf_counter()
            raw_stamp = cloud_msg.header.stamp.to_sec()
            t_begin = raw_stamp - self.lidar_time_delay
            points = pointcloud2_to_numpy(cloud_msg)
            if points.size == 0:
                rate.sleep()
                continue

            curvature_last = points[-1, 4] if points.shape[0] > 0 else 0.0
            duration = max(0.0, float(curvature_last)) * 1e-3
            t_end = t_begin + duration

            insufficient_imu = False
            with self.lock:
                imu_seq: List[ImuSample] = []
                if not self.imu_buf or self.imu_buf[-1].t < t_end:
                    self.cloud_buf.appendleft(cloud_msg)
                    insufficient_imu = True
                else:
                    while self.imu_buf and self.imu_buf[0].t <= t_end:
                        imu_seq.append(self.imu_buf.popleft())
                    if not imu_seq:
                        insufficient_imu = True

            if insufficient_imu:
                rate.sleep()
                continue

            predict_t0 = time.perf_counter()
            self.state = self.est.predict(self.state, imu_seq, t_end)

            lidar_frame = LidarFrame(t_begin=t_begin, t_end=t_end, points=points)
            self.state = self.est.update_with_lidar(self.state, lidar_frame)
            iteration_states = self.est.consume_iteration_states()
            if iteration_states:
                rospy.logdebug(
                    "r3live_py_mapping: consumed %d iteration snapshots at t=%.6f",
                    len(iteration_states),
                    t_end,
                )

            self.publish_odom_and_path(self.state, t_end)
            if self.state.last_update_time is None:
                self.state.last_update_time = t_end
            if self.first_imu_time is not None:
                snapshots: List[State] = []
                snapshots.extend(iteration_states)
                if not snapshots or snapshots[-1].last_update_time != self.state.last_update_time:
                    snapshots.append(self.state)
                self._log_snapshots(snapshots)
            self.publish_map_if_needed(t_end)
            if self.first_imu_time is not None:
                rel_time = float(self.state.last_update_time) - float(self.first_imu_time)
                duration = time.perf_counter() - frame_start
                self._lio_costtime_fp.write(f"{rel_time:.6f} {duration:.6f}\n")
                self._lio_costtime_fp.flush()
            rate.sleep()

    def _log_snapshots(self, snapshots: List[State]) -> None:
        if not snapshots or self.first_imu_time is None:
            return
        final_snapshot = snapshots[-1]
        try:
            rospy.loginfo(
                "[debug] t=%.3f pos=%s vel=%s cov_diag0=%.3f",
                float(final_snapshot.last_update_time)
                if final_snapshot.last_update_time is not None
                else float("nan"),
                final_snapshot.pos_end,
                final_snapshot.vel_end,
                float(final_snapshot.cov[0, 0])
                if final_snapshot.cov is not None
                else float("nan"),
            )
            self.lio_logger.write(final_snapshot, self.first_imu_time)
            self._log_lines += 1
            if self._log_lines == 1 or self._log_lines % 100 == 0:
                rospy.loginfo(
                    "r3live_py_mapping: 累计写入 %d 行 lic_lio.log",
                    self._log_lines,
                )
        except Exception as exc:
            rospy.logwarn("r3live_py_mapping: log snapshot failed: %s", exc)

    def _cleanup(self) -> None:
        try:
            self.lio_logger.close()
        except Exception:
            pass
        try:
            self._lio_costtime_fp.close()
        except Exception:
            pass

    def _log_initial_state(self) -> None:
        if self.first_imu_time is None:
            return
        try:
            rospy.loginfo(
                "r3live_py_mapping: initial snapshot pos=%s vel=%s",
                self.state.pos_end,
                self.state.vel_end,
            )
            self.lio_logger.write(self.state, self.first_imu_time, timestamp=self.first_imu_time)
            self._log_lines += 1
            rospy.loginfo("r3live_py_mapping: wrote initial state snapshot")
        except Exception as exc:
            rospy.logwarn("r3live_py_mapping: failed to write initial state: %s", exc)

    def publish_odom_and_path(self, state: State, stamp: float):
        odom = Odometry()
        odom.header.stamp = rospy.Time.from_sec(stamp)
        odom.header.frame_id = self.world_frame
        odom.child_frame_id = "aft_mapped"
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

    def publish_map_if_needed(self, stamp: float) -> None:
        if not self.publish_feature_map:
            return
        self._frame_count += 1
        if self._frame_count % self.map_publish_step != 0:
            return
        map_pts = self.est.get_current_map_points()
        if not map_pts:
            return
        msg = lidar_points_to_pointcloud2(map_pts, self.map_frame, stamp)
        self.pub_map.publish(msg)


def main():
    rospy.init_node("r3live_py_mapping")
    node = MappingNode()
    node.spin()


if __name__ == "__main__":
    main()
