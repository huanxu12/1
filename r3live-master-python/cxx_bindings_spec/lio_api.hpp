// 仅为绑定签名规范（不参与编译），请在 C++ 仓库内按需实现
#pragma once
#include <memory>
#include <vector>
#include "types.hpp"

class LioHandle;

std::unique_ptr<LioHandle> initialize_lio(const LioParams& params, const State29& init_state);

State29 process_lio_frame(
  LioHandle& handle,
  const std::vector<LidarPoint>& frame_pts,
  const std::vector<ImuSample>& imu_since_last,
  double frame_begin_time,
  double frame_end_time);

std::vector<LidarPoint> get_current_map(LioHandle& handle); // 可选

