#pragma once

#include <memory>
#include <vector>
#include <deque>

#include <sensor_msgs/Imu.h>

#include "loam/IMU_Processing.hpp"
#include "python_api/types.hpp"

namespace python_api
{

std::unique_ptr<ImuProcess> create_imu_process();

State29 imu_preintegration(ImuProcess &proc,
                           const State29 &state,
                           const std::vector<ImuSample> &imu_buffer,
                           double end_pose_dt);

State29 imu_process(ImuProcess &proc,
                    const State29 &state,
                    double lidar_beg_time,
                    double lidar_end_time,
                    const std::vector<LidarPoint> &points,
                    const std::vector<ImuSample> &imu_buffer,
                    std::vector<LidarPoint> &undistorted_points);

void lic_point_cloud_undistort(ImuProcess &proc,
                               const State29 &state,
                               double lidar_beg_time,
                               double lidar_end_time,
                               const std::vector<LidarPoint> &points,
                               const std::vector<ImuSample> &imu_buffer,
                               std::vector<LidarPoint> &undistorted_points);

} // namespace python_api
