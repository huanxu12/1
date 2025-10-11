# Photometric 绑定实现计划（阶段 4 草案）

> 目标：将 C++ `R3LIVE::vio_photometric` 能力通过 `r3live_core` 暴露给 Python，并在 `r3live_py` 中完成调用路径，使迁移计划阶段 4（Photometric + 在线标定）具备落地条件。

## 1. C++ 侧依赖梳理

`R3LIVE::vio_photometric` 运行时涉及以下数据结构：

| 数据 | 来源 | 说明 |
| ---- | ---- | ---- |
| `StatesGroup state_in/out` | 当前姿态/外参状态 | 已由 `python_api/types.*` 映射为 `State29` |
| `Rgbmap_tracker &op_track` | 视觉跟踪结果 | 维护 `m_map_rgb_pts_in_last_frame_pos` / `m_map_rgb_pts_in_current_frame_pos`（彩色三维点匹配）|
| `Image_frame` | 当前图像、灰度图、时间戳 | 在 C++ VIO 管线中由 `r3live_vio.cpp` 管理 |
| 摄像头内参/外参、Huber 阈值等 | `VioParams` / `r3live_config.yaml` | 现已通过 `VioParams` 暴露 |

函数内部还依赖：

- `RGB_pts`：封装世界坐标点、颜色、协方差、像素速度等信息。
- `Global_map`：提供彩色点云及其 KD 树，用于 Photometric 残差计算。
- `get_huber_loss_scale` 等工具函数（已有绑定需求）。

## 2. 与 `PhotometricMeasurement` 的字段映射

当前位置定义：

- `PhotometricTrack`（Python）：`id, pt_world, uv, velocity, rgb_map, rgb_obs, rgb_obs_dx, rgb_obs_dy, rgb_cov, valid`。
- `PhotometricMeasurement`：`tracks`, `image_time`。

需补充字段：

1. **图像导数**：`vio_photometric` 需要 `obs_rgb_dx/dy`，Python 侧已在 `VioNode` 中使用 Sobel 计算后写入测量。
2. **追踪持久化**：`m_map_rgb_pts_in_last_frame_pos` / `m_map_rgb_pts_in_current_frame_pos` 用指针索引 `RGB_pts`。当前实现暂以观测颜色填充 `rgb_map`（无真实地图颜色），需后续接入彩色地图。

## 3. C++ 绑定建议

### 3.1 API 设计

```cpp
namespace r3live_python {
class PhotometricHandle {
  public:
    PhotometricHandle(const VioParams&, const PhotometricInitConfig&);
    State29 run(const State29&, const PhotometricMeasurement&);
  private:
    R3LIVE::Rgbmap_tracker tracker_;
    std::shared_ptr<Image_frame> img_frame_;
    Global_map map_stub_;
};
}
```

思路：保留一个轻量 wrapper，将 `PhotometricMeasurement` 转回 `RGB_pts` / `Image_frame`，调用 `vio_photometric` 后返回状态。

### 3.2 必需的 C++ 工程改动

1. 从 `RGB_pts`、`Image_frame` 中抽取必要成员到 `python_api/photometric_api.cpp` 可见范围。
2. 补充 `python_api/photometric_api.cpp`：
   - 构造 `Image_frame`，填充 RGB 图与梯度。
   - 根据测量轨迹创建临时 `RGB_pts` 向量，并映射到 `Rgbmap_tracker::m_map_rgb_pts_in_current_frame_pos`。
   - 调用 `R3LIVE::vio_photometric`。
3. 视情况将 `get_huber_loss_scale`、`Photometric` 相关常量暴露为独立函数。

## 4. Python 侧待办

1. **测量构建**：在 `VioNode` 中（或单独模块）从当前跟踪点生成 `PhotometricMeasurement`：
   - 获取世界点彩色信息与协方差（需从地图中查询，可能需要扩展 `r3live_core` 接口以返回彩色点属性）。
   - 计算像素速度（已在 `Tracks` 中保留，可复用）。
2. **调用逻辑**：在视觉更新后调用 `Estimator.update_with_photometric`。若 C++ 绑定尚未完成，应保持 graceful fallback。
3. **验证扩展**：待 Photometric 接入后，更新 `R3LIVE_Python_Verification_Guide_CN.md`，新增 Photometric 校验步骤与阈值。

## 5. 里程碑拆解

1. **M1：C++ Wrapper 原型**
   - 构建 `PhotometricHandle`，支持最小化输入（静态图像 + 点集）。
   - Python 侧调用成功返回状态。
2. **M2：Python 测量管线**
   - `VioNode` 基于真实跟踪结果构造测量；绑定 photometric handle。
3. **M3：实测对齐 & 文档更新**
   - 使用样例 bag 生成 Photometric 日志，与 C++ 版比对。
   - 更新验收文档与自动化脚本。

## 6. 风险与待确认项

- `RGB_pts` 包含大量属性（如信息矩阵、调试颜色），需确认 Photometric 只依赖 `pt_world`、`rgb`、`rgb_cov`、`velocity`。
- `Image_frame::get_rgb` 内部依赖 `m_img`、`m_img_interp` 等，需要保证 Python 生成的图像格式兼容。
- 线程安全：`Rgbmap_tracker` 默认持有 OpenCV Mat，跨线程调用需注意 GIL 释放与 C++ 互斥锁。

## 7. 现状汇总（2025-04-XX）

| 项目 | 状态 | 备注 |
| ---- | ---- | ---- |
| PhotometricHandle C++ 实现 | 已完成 | 通过 `r3live_core` 暴露 `PhotometricHandle`、`set_map_colors`、`get_map_colors`、`run` 接口 |
| Python 侧测量构造 | 已完成 | `VioNode` 在 `_build_photometric_measurement` 中构造测量并回写颜色缓存 |
| Photometric 彩色地图 | 已完成 | `VioNode` 支持读取 C++ `Global_map` 导出的 `test.r3live`（`r3live_python/photometric_map_path`），按初始彩色地图填充 `PhotometricHandle` |
| Photometric 验证案例 | 部分完成 | 需根据 `cost_time_logger.log` 中 `Vio_f2m` 及 `photometric_measurement.pkl` 输出补充正式验证记录 |

当前实现通过加载 C++ `Global_map` 导出的 `test.r3live`（NPZ/`*.r3live`，包含 `points/colors`）为 `PhotometricHandle` 建立初始彩色地图，并持续利用测量更新颜色缓存，满足迁移计划阶段 4“接入彩色地图数据”的要求。后续工作集中在完善验证脚本与误差指标整理。

### 问题追踪（2025-10-10）
- C++ 基准无 GUI 环境启动失败：须确保容器内使用的 `r3live_vio.cpp` 已包含 `DISPLAY` 运行时检测，重新 `catkin_make` 后应看到 “DISPLAY not available at runtime, disable control panel window.” 的提示。
- 彩色地图加载缺失：若 Python 端未打印 “photometric map 载入成功”，请检查 `photometric_map_path` 是否指向最新生成的 `/root/catkin_ws/src/r3live-master/r3live_output_c++/test.r3live`，必要时重新运行 C++ 基准并复制到 `baseline/`。
- 资源占用：`Global_map` 预留点数已通过参数 `r3live_common/rgb_map_prealloc_points` 控制（默认 8–16 M 条，自动按可用内存收缩），Python 端按 `photometric_map_batch_size` 分批写入，避免一次性占用 >2× 内存；如仍出现 `std::bad_alloc`，需确认是否超出容器限制，并在 `docs/environment_notes.md` 记录新的观察。

---

本计划将随阶段 4 验证与上线推进持续更新，请在动手改动前再次确认依赖状态。
