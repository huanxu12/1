# R3LIVE C++ → Python 编排移植计划（最终版）

## 0. 执行规则（必须遵守）

- 严格按照本计划文档的阶段与步骤执行。
- 每完成一个“任务/步骤”，必须立即进行“回顾与比较”：
  - 对照计划预期与实际产出、位置、接口、依赖与行为。
  - 若出现任何偏差（命名、目录、接口、工具链、语义差异等），必须在输出中显著标注并说明原因与修正方案。
  - 将该规则纳入后续所有执行与提交，直至项目完成。

## 1. 目标与范围

- 目标
  - 以“Python 编排 + C++ 算子”的模式完成等价移植，确保与原 C++ 行为尽量一致（轨迹、残差、重投影误差）。
  - 预置稳定的接口与数据契约，便于未来替换为 Transformer++ MoE 等新实现。
- 范围
  - Python：ROS 回调、缓冲与同步、参数加载、任务编排、可视化/日志。
  - C++：IMU 预积分与去畸变、iKD-Tree、LIO 每帧迭代（H/ESIKF/协方差/地图更新）、李群算子；VIO 重投影 ESIKF（首期绑定）、Photometric（后续）。

## 2. 环境与前置假设

- OS/ROS：Linux + ROS1（建议 Ubuntu 20.04 + ROS Noetic）
- Python：3.8–3.10（搭配系统 NumPy），使用 venv
- 绑定：pybind11
- 点云来源：直接订阅 `/laser_cloud_flat`，不重写前端
- 依赖：Eigen、PCL、OpenCV、Boost、OpenMP、catkin；保持与现有 C++ 目标一致

## 3. 架构与分层

- 算子层（C++，经 pybind11 暴露为 `r3live_core`）
  - IMU 预积分/去畸变、iKD-Tree（完整 FOV 盒增删）、LIO 每帧更新、李群算子、VIO 重投影 ESIKF
- 编排层（Python）
  - 统一接口（ABC）+ 数据契约（dataclass），ROS I/O 仅在边界转换；内部全部使用契约类型
  - LIO 节点与 VIO 节点分离

## 4. 行为一致性约束

- 全双精度（double）
- 单位与坐标系一致（m、s、rad）
- LiDAR 点内时间从 `curvature` 字段读取（与 C++ 一致）
- 与 C++ 相同的阈值、Huber 损失、体素/下采样、FOV 盒增删与迭代收敛规则
- 李群运算与右雅可比使用 C++ 版本

## 5. 必须绑定的 C++ 模块与参考位置

- IMU/去畸变
  - `imu_preintegration(...)`：`r3live/src/loam/IMU_Processing.cpp:157`
  - `lic_point_cloud_undistort(...)`：`r3live/src/loam/IMU_Processing.cpp:307`
  - `Process(...)`（传播+去畸变）：`r3live/src/loam/IMU_Processing.cpp:431`
- iKD-Tree（动态 KD 树）
  - `r3live/src/loam/include/kd_tree/ikd_Tree.cpp:1`
- LIO 每帧更新（抽取为纯 API）
  - 主循环核心：`r3live/src/r3live_lio.cpp:493`
  - FOV 盒增删：`r3live/src/r3live_lio.cpp:260`
- 李群与工具
  - `r3live/src/loam/include/so3_math.h:1`
  - `r3live/src/loam/include/common_lib.h:220`
- VIO 重投影 ESIKF（建议首期绑定）
  - `r3live/src/r3live_vio.cpp:609`
- 状态定义（对齐 29 维）
  - `r3live/src/loam/include/common_lib.h:310`

## 6. 新增/修改文件清单（C++ 侧）

- 修改 `r3live/CMakeLists.txt:1`
  - 增加：`option(BUILD_PYTHON_BINDINGS ON)`
  - 引入：pybind11、Python3/NumPy
  - 新增目标：
    - `pybind11_add_module(r3live_core MODULE \
      bindings/r3live_core_bindings.cpp \
      r3live/src/python_api/types.cpp \
      r3live/src/python_api/lio_api.cpp \
      r3live/src/loam/IMU_Processing.cpp \
      r3live/src/loam/include/kd_tree/ikd_Tree.cpp)`
  - 链接：`${Boost_LIBRARIES} ${OpenCV_LIBS} ${PCL_LIBRARIES} ${catkin_LIBRARIES} OpenMP::OpenMP_CXX`
  - 构建后复制 `r3live_core.*.so` 到 `r3live_py/`
- 新增（轻 API 与 POD）
  - `r3live/src/python_api/types.hpp`：`ImuSample`、`LidarPoint`、`State29`、`LioParams`、`VioParams`
  - `r3live/src/python_api/types.cpp`：Eigen/Std 与 POD 转换辅助
  - `r3live/src/python_api/lio_api.hpp|cpp`：
    - `class LioHandle { State29 state; KD_TREE tree; LioParams params; ... }`
    - `std::unique_ptr<LioHandle> initialize_lio(const LioParams&, const State29&)`
    - `State29 process_lio_frame(LioHandle&, const std::vector<LidarPoint>&, const std::vector<ImuSample>&, double t_beg, double t_end)`
    - `std::vector<LidarPoint> get_current_map(LioHandle&)`（可选）
  - `r3live/src/python_api/vio_api.hpp|cpp`（推荐）：
    - `State29 vio_esikf_step_cpp(const State29&, Tracks, ImageFrame, VioParams)`
- 新增（绑定入口）
  - `bindings/r3live_core_bindings.cpp`：导出上述类/函数与李群工具

## 7. Python 包与节点

- 接口与契约
  - `r3live_py/core/interfaces.py`：`StateEstimator`、`VisualFrontend`、`MapBackend`、`PhotometricCost`
  - `r3live_py/core/types.py`：`ImuSample`、`LidarPoint`、`LidarFrame`、`ImageFrame`、`Tracks`、`State`
  - `r3live_py/core/registry.py`：`create_instance(qualified_class_path, **cfg)`
- 经典实现（默认）
  - `r3live_py/modules/classic/esikf_estimator.py`
    - `initialize`：调用 `r3live_core.initialize_lio`
    - `predict`：`ImuProcess.imu_preintegration` 到目标时刻
    - `update_with_lidar`：`process_lio_frame(...)`
    - `update_with_vision`：`vio_esikf_step_cpp(...)`（无 photometric）
  - `r3live_py/modules/classic/visual_frontend.py`：OpenCV LK 光流 + 图像矫正
- ROS 节点
  - `r3live_py/nodes/mapping_node.py`
    - 订阅 `/livox/imu`、`/laser_cloud_flat`；以 LiDAR 帧尾触发（复刻 `sync_packages`）
    - 首帧 `initialize_lio`；每帧调用 `process_lio_frame`
    - 发布 `/aft_mapped_to_init`、`/Laser_map`、`/path`
  - `r3live_py/nodes/vio_node.py`
    - 订阅 `/camera/image_color`；按配置控制帧率
    - 设置内/外参与 remap；IMU 预积分至 `t_image + td_ext_i2c`
    - 选择/投影/光流追踪；`vio_esikf_step_cpp` 更新；发布 `/camera_odom`、`/camera_path`
- 参数映射
  - `r3live_py/utils/params.py`：从 `config/r3live_config.yaml` 一一映射到 `LioParams`、`VioParams`、初始 `State29`

## 8. 数据契约（核心字段）

- `ImuSample`：`t, ax, ay, az, gx, gy, gz`
- `LidarPoint`：`x, y, z, intensity, curvature`（curvature 存点内相对时间）
- `LidarFrame`：`t_begin, t_end, points(Nx5)`
- `ImageFrame`：`t, img(np.ndarray HxWx3), K(3x3), dist(5)`
- `Tracks`：`ids, pts_prev, pts_curr, vel, valid_mask`
- `State/State29`：对齐 `StatesGroup` 29 维（位姿/速度/bg/ba/重力 + 外参/内参/时间偏移增量），含 `cov` 与 `last_update_time`

## 9. 同步与时序

- 触发以 LiDAR 帧尾为准（确保 `last_imu_time >= lidar_end_time`）
- `lidar_time_delay` 常量先用参数；`td_ext_i2c` 由 VIO ESIKF 累积自增量 `td_ext_i2c_delta`
- 图像预测到 `t_image + td_ext_i2c`（与 C++ 相同）

## 10. 验证与验收

- 输出与 C++ 等价日志（复刻 `dump_lio_state_to_log` 格式）：参考 `r3live/src/r3live_vio.cpp:157` 附近
  - 时间、姿态（SO3 log）、位置、速度、bg/ba、重力、外参（角轴+平移）、内参（fx,fy,cx,cy）、`td_ext_i2c/td_ext_i2c_delta`
- 分阶段校验
  1) IMU-only：预积分 + 去畸变（不更新）
  2) LIO-only：匹配内点数/残差均值/迭代次数/轨迹重叠
  3) VIO 重投影（无 photometric）
  4) 在线标定项与 photometric（后续）
- 验收阈值（建议）
  - 姿态（角轴）< 0.2°
  - 位置漂移 < 5 cm/100 m
  - 重投影 RMSE 差 < 0.2 px
  - LIO 残差均值差 < 5%

## 11. 实施阶段与里程碑

- 阶段 1（绑定与提炼）
  - 完成 `ImuProcess`、`KD_TREE`、李群工具绑定
  - 提炼 `LioHandle` + `initialize_lio/process_lio_frame`
  - 产出 `r3live_core` 并可导入
- 阶段 2（LIO 节点跑通）
  - 实现 `mapping_node.py`，发布 Odom/Path/Map
  - 复刻日志输出，完成 LIO-only 对齐
- 阶段 3（VIO 重投影）
  - 绑定 `vio_esikf_step_cpp`，实现 `vio_node.py`
  - 完成重投影对齐与路径发布
- 阶段 4（增强与补全）
  - 可选：Photometric 与在线标定在 C++ 算子层补齐
  - 可选：绑定 `Global_map` 完整彩色地图（如需颜色完全一致）
  - 当前实现：Python VIO 支持从 C++ 导出的 `test.r3live`（NPZ）加载 `points/colors` 并为 photometric 更新提供地图颜色，可通过 `r3live_python/photometric_map_path` 或 `photometric_map_path` launch 参数指定。
- 阶段 5（文档与示例）
  - `README_Python.md`、`launch` 文件、对齐评测脚本

## 12. 性能与并发

- Python 不做大矩阵/稀疏求解/树检索/点到面构造；全部交给 C++
- OpenMP 保持开启；Python 避免长时间持有 GIL（必要时后台线程调用绑定函数）
- 光流用 OpenCV（C++ 内核）
- LIO/VIO 两节点分离，调度更稳

## 13. 风险与对策

- 数值差异：H 构造、ESIKF 求解、匹配/拟合全部在 C++ 执行，减少 Python 参与
- ROS/PCL 类型侵入：仅在节点边界转换；内部全用契约类型
- 平台差异：坚持 Linux + ROS1；避免 Windows/ROS2 额外偏差
- 性能风险：必要时后台线程调用绑定函数；若 VIO Python 版本不足则尽快下沉 C++

## 14. 关键文件参考（源码定位）

- LIO 每帧核心：`r3live/src/r3live_lio.cpp:493`
- FOV 盒增删：`r3live/src/r3live_lio.cpp:260`
- IMU 核心：`r3live/src/loam/IMU_Processing.cpp:62`, `:101`, `:157`, `:307`, `:431`
- 状态定义：`r3live/src/loam/include/common_lib.h:310`
- VIO 重投影：`r3live/src/r3live_vio.cpp:609`
- 图像回调：`r3live/src/r3live_vio.cpp:342`

## 15. 交付物

- `r3live_core` Python 模块（pybind11 产物）
- `r3live_py` Python 包（接口与契约、经典实现、两个 ROS 节点、工具）
- `README_Python.md`（构建与运行指南）
- 启动文件（Python 版）与对齐评测脚本

## 16. 下一步（执行起点）

- 产出以下骨架，作为第一批提交：
  - `bindings/r3live_core_bindings.cpp`：导出类与函数签名
  - `r3live/src/python_api/lio_api.hpp|cpp`：`LioHandle` 与 `initialize/process` 函数签名
  - `r3live_py/nodes/mapping_node.py` 与 `r3live_py/nodes/vio_node.py`：最小可运行模板（含参数加载、话题映射、同步策略）
  - `r3live_py/utils/params.py`：从 `config/r3live_config.yaml` 生成 `LioParams/VioParams/State29` 的映射器

> 注：为遵循“所有移植产出文件均置于 r3live-master-python 目录”的要求，本计划文档从仓库根目录移动到当前路径。
