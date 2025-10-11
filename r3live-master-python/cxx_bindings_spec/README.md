# r3live_core C++ 绑定规范（pybind11）

本目录提供 C++ 端应实现并通过 pybind11 暴露给 Python 的算子层接口“规范与签名”，用于指导在 C++ 仓库编写绑定代码。构建产物应为 Python 扩展模块 `r3live_core`，并复制到 `r3live-master-python` 目录（或安装到 Python 环境）以供导入。

## 模块概述

- 模块名：`r3live_core`
- 语言：C++14 + pybind11
- 依赖：Eigen、PCL、OpenCV、Boost、OpenMP、catkin、pybind11、Python3/NumPy

## 必须暴露的类型与函数

1) POD/轻量类型（见同目录 `types.hpp`）
   - `ImuSample`、`LidarPoint`、`State29`、`LioParams`、`VioParams`

2) LIO 句柄与 API（见 `lio_api.hpp`）
   - `std::unique_ptr<LioHandle> initialize_lio(const LioParams&, const State29&)`
   - `State29 process_lio_frame(LioHandle&, const std::vector<LidarPoint>&, const std::vector<ImuSample>&, double t_beg, double t_end)`
   - `std::vector<LidarPoint> get_current_map(LioHandle&)`（可选）

3) VIO 重投影 ESIKF（见 `vio_api.hpp`，推荐首期实现）
   - `State29 vio_esikf_step_cpp(const State29&, const Tracks&, const ImageFrame&, const VioParams&)`

4) 李群与工具函数
   - `Exp`、`SO3_LOG`、右雅可比与其逆

5) 现有类的绑定（可选最小集）
   - `ImuProcess`（`imu_preintegration`、`lic_point_cloud_undistort`、`Process`）
   - `KD_TREE`（`set_downsample_param`、`Build`、`Add_Points`、`size`）

## 参考实现位置（C++ 仓库）

- LIO 主循环核心：`r3live/src/r3live_lio.cpp:493`
- FOV 盒增删：`r3live/src/r3live_lio.cpp:260`
- IMU/去畸变：`r3live/src/loam/IMU_Processing.cpp:157`, `:307`, `:431`
- 状态定义：`r3live/src/loam/include/common_lib.h:310`
- VIO 重投影：`r3live/src/r3live_vio.cpp:609`

## 绑定入口示例

参见 `bindings/r3live_core_bindings.cpp` 骨架文件，按需补全。

## 构建与交付

- 在 C++ 仓库使用 `pybind11_add_module(r3live_core MODULE ...)` 方式构建。
- 将生成的 `r3live_core.*.so/.pyd` 复制到 `r3live-master-python/`（或安装到 Python 环境）。

