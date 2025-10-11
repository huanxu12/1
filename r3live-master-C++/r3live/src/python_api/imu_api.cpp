#include "python_api/imu_api.hpp"

#include "python_api/types.hpp"

namespace python_api
{

namespace
{

sensor_msgs::Imu::Ptr to_ros_imu(const ImuSample &imu)
{
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu());
    msg->header.stamp = ros::Time(imu.t);
    msg->linear_acceleration.x = imu.ax;
    msg->linear_acceleration.y = imu.ay;
    msg->linear_acceleration.z = imu.az;
    msg->angular_velocity.x = imu.gx;
    msg->angular_velocity.y = imu.gy;
    msg->angular_velocity.z = imu.gz;
    return msg;
}

void fill_measure_group(MeasureGroup &measures,
                        double lidar_beg_time,
                        double lidar_end_time,
                        const std::vector<LidarPoint> &points,
                        const std::vector<ImuSample> &imu_buffer)
{
    measures.lidar_beg_time = lidar_beg_time;
    measures.lidar_end_time = lidar_end_time;
    measures.lidar->clear();
    measures.lidar->points.resize(points.size());
    for (std::size_t i = 0; i < points.size(); ++i)
    {
        const auto &src = points[i];
        auto &dst = measures.lidar->points[i];
        dst.x = static_cast<float>(src.x);
        dst.y = static_cast<float>(src.y);
        dst.z = static_cast<float>(src.z);
        dst.intensity = static_cast<float>(src.intensity);
        dst.curvature = static_cast<float>(src.curvature);
    }
    measures.lidar->width = measures.lidar->points.size();
    measures.lidar->height = 1;
    measures.lidar->is_dense = false;

    measures.imu.clear();
    for (const auto &imu : imu_buffer)
    {
        measures.imu.emplace_back(to_ros_imu(imu));
    }
}

void cloud_to_vector(const pcl::PointCloud<PointType>::Ptr &cloud, std::vector<LidarPoint> &out)
{
    out.clear();
    out.reserve(cloud->points.size());
    for (const auto &pt : cloud->points)
    {
        LidarPoint dst;
        dst.x = pt.x;
        dst.y = pt.y;
        dst.z = pt.z;
        dst.intensity = pt.intensity;
        dst.curvature = pt.curvature;
        out.push_back(dst);
    }
}

} // namespace

std::unique_ptr<ImuProcess> create_imu_process()
{
    return std::make_unique<ImuProcess>();
}

State29 imu_preintegration(ImuProcess &proc,
                           const State29 &state,
                           const std::vector<ImuSample> &imu_buffer,
                           double end_pose_dt)
{
    StatesGroup internal;
    State29ToStatesGroup(state, internal);

    std::deque<sensor_msgs::Imu::ConstPtr> ros_queue;
    ros_queue.resize(imu_buffer.size());

    for (std::size_t i = 0; i < imu_buffer.size(); ++i)
    {
        ros_queue[i] = to_ros_imu(imu_buffer[i]);
    }

    StatesGroup propagated = proc.imu_preintegration(internal, ros_queue, end_pose_dt);
    return StatesGroupToState29(propagated);
}

State29 imu_process(ImuProcess &proc,
                    const State29 &state,
                    double lidar_beg_time,
                    double lidar_end_time,
                    const std::vector<LidarPoint> &points,
                    const std::vector<ImuSample> &imu_buffer,
                    std::vector<LidarPoint> &undistorted_points)
{
    StatesGroup internal;
    State29ToStatesGroup(state, internal);
    MeasureGroup measures;
    fill_measure_group(measures, lidar_beg_time, lidar_end_time, points, imu_buffer);
    pcl::PointCloud<PointType>::Ptr undistorted(new pcl::PointCloud<PointType>());
    proc.Process(measures, internal, undistorted);
    cloud_to_vector(undistorted, undistorted_points);
    return StatesGroupToState29(internal);
}

void lic_point_cloud_undistort(ImuProcess &proc,
                               const State29 &state,
                               double lidar_beg_time,
                               double lidar_end_time,
                               const std::vector<LidarPoint> &points,
                               const std::vector<ImuSample> &imu_buffer,
                               std::vector<LidarPoint> &undistorted_points)
{
    StatesGroup internal;
    State29ToStatesGroup(state, internal);
    MeasureGroup measures;
    fill_measure_group(measures, lidar_beg_time, lidar_end_time, points, imu_buffer);
    pcl::PointCloud<PointType>::Ptr undistorted(new pcl::PointCloud<PointType>());
    proc.lic_point_cloud_undistort(measures, internal, *undistorted);
    cloud_to_vector(undistorted, undistorted_points);
}

} // namespace python_api
