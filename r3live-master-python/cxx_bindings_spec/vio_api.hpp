// 仅为绑定签名规范（不参与编译），请在 C++ 仓库内按需实现
#pragma once
#include "types.hpp"

// 建议在 C++ 侧定义 Tracks 与 ImageFrame 的轻量结构，或通过 pybind11/numpy 传递
struct Track2D {
  int id;
  double u_prev, v_prev;
  double u_curr, v_curr;
  double du, dv; // 像素速度
  bool valid;
};

struct ImageFrameLite {
  double t;
  // 可包含 K、dist 或使用全局参数
};

State29 vio_esikf_step_cpp(
  const State29& state_in,
  const std::vector<Track2D>& tracks,
  const ImageFrameLite& image,
  const VioParams& params);

