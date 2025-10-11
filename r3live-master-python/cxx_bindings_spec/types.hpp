// 仅为绑定签名规范（不参与编译），请在 C++ 仓库内按需实现
#pragma once
#include <vector>
#include <Eigen/Core>

struct ImuSample {
  double t;
  double ax, ay, az;
  double gx, gy, gz;
};

struct LidarPoint {
  double x, y, z;
  double intensity;
  double curvature; // 点内相对时间
};

struct State29 {
  Eigen::Matrix3d rot_end;
  Eigen::Vector3d pos_end;
  Eigen::Vector3d vel_end;
  Eigen::Vector3d bias_g;
  Eigen::Vector3d bias_a;
  Eigen::Vector3d gravity;
  Eigen::Matrix3d rot_ext_i2c;
  Eigen::Vector3d pos_ext_i2c;
  double td_ext_i2c_delta;
  Eigen::Matrix<double,4,1> cam_intrinsic; // fx, fy, cx, cy
  Eigen::Matrix<double,29,29> cov;
  double last_update_time;
  double td_ext_i2c;
};

struct LioParams {
  int lio_update_point_step{4};
  int max_iteration{2};
  double lidar_time_delay{0.0};
  double filter_size_map{0.3};
  double fov_degree{360.0};
  // 其余参数按需补充
};

struct VioParams {
  int image_width{1280};
  int image_height{1024};
  Eigen::Matrix3d K{Eigen::Matrix3d::Identity()};
  Eigen::Matrix<double,5,1> dist{Eigen::Matrix<double,5,1>::Zero()};
  Eigen::Matrix3d ext_R{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d ext_t{Eigen::Vector3d::Zero()};
  int estimate_i2c_extrinsic{1};
  int estimate_intrinsic{1};
  int maximum_vio_tracked_pts{600};
  double image_downsample_ratio{1.0};
  double cam_measurement_weight{1e-3};
  int esikf_iter_times{2};
  double huber_outlier_threshold{1.0};
};
