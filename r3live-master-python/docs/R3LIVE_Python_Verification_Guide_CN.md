# R3LIVE Python 版分阶段验证指引

本指引对应迁移计划 §10，说明如何在 `r3live-master-python` 仓库中完成 IMU-only、LIO-only、VIO（重投影）三个阶段的对齐验证。目标是复刻 C++ 版日志/轨迹，并使用现有脚本进行量化比对。

## 最新验证结论（2025-01-19，更新于 2025-01-19）

- **验证环境**：Docker 容器基于 `ros:noetic`，工作空间 `/root/catkin_ws`，bag 使用 `r3live_bag/degenerate_seq_01.bag`，配置 `r3live-master-python/config/r3live_config.yaml` 与 C++ 仓库保持同步；输出目录分别为 `r3live_output_c++`、`r3live_output_python`、`r3live_output_python_lio`、`r3live_output_python_vio`。
- **LIO 对齐结果**：2025-10-09 复测确认 `r3live_output_python/lic_lio.log` 与 C++ 日志逐项一致；Python 版日志额外记录首行“初始快照”且时间列归零（首帧 `0.000000000`），C++ 保留原始采集时间（首帧约 `0.297092`），对比时可忽略首行或对 C++ 日志减去首帧时间。
- **VIO 状态**：重投影 ESIKF 轨迹基本对齐，视觉前端仍为简化 LK + RANSAC，耗时与 C++ 版存在差距；Photometric 更新现已支持从 `photometric_map_path` 预载彩色地图，`Vio_f2m` 耗时取决于可用彩色点数量，建议在验证前确认彩色地图路径可读。
- **离线地图产物**：`launch/r3live_py_bag.launch` 默认传入 `record_offline_map=true`；当 `run_vio:=true` 启动 VIO 节点时，Python 日志目录会生成 `rgb_pt.pcd` 与 `test.r3live`，格式与 C++ 输出一致。
- **Photometric 彩色地图**：VIO 节点支持在启动时加载 `r3live_python/photometric_map_path`（默认可指向 C++ 基准导出的 `/root/catkin_ws/src/r3live-master/r3live_output_c++/test.r3live`），并利用其中的 `points/colors` 对 photometric 测量进行帧到地图对齐；也可通过 launch 参数 `photometric_map_path:=...` 或环境变量 `R3LIVE_PHOTO_MAP` 指定文件。若 C++ 侧仅生成 `rgb_pt.pcd`，请在 Python 仓库根目录运行 `python3 tools/convert_photometric_map.py --pcd /root/catkin_ws/src/r3live-master/r3live_output_c++/rgb_pt.pcd --output /root/catkin_ws/src/r3live-master/r3live_output_c++/test.r3live --overwrite` 以生成符合计划的 NPZ 彩色地图。（2025-10-09 已确认脚本输出 `test.r3live` 点数 2,668,147，可直接被 Python 节点加载。）
- **注意事项**：
  1. 逐项比较日志时需对首帧时间做归一化处理，避免时间偏移导致误判；
  2. Photometric 补齐前，`tools/compare_logs.py` 的统计仅覆盖 IMU/LIO/VIO 重投影，光度残差需额外关注；
  3. 结束节点请使用 `Ctrl+C` 或 `rosnode kill`，确保 `_cleanup` 钩子输出离线地图文件；
  4. 验证脚本与 bag 播放命令见下文章节，可直接复现。

## 0. 前置条件

- 已构建可导入的 `r3live_core`（见 `README_Python.md` 构建章节）。
- Python 运行环境满足 `rospy`, `numpy`, `opencv-python`, `PyYAML`, `sensor_msgs`, `cv_bridge` 等依赖。
- 准备对齐用 rosbag（例如 `r3live_bag/` 内提供的样例）和 C++ 版基准日志。
  - 标准样例：`degenerate_seq_01.bag`（85 s，857 帧 Livox 点云 / 17474 帧 IMU / 1713 帧彩色图像）。在容器内默认路径为 `/root/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag`。
- 默认使用 `r3live-master-python/config/r3live_config.yaml`，该文件已与 `r3live-master-C++/config/r3live_config.yaml`（2025-10-05 版本）同步，`max_iteration`、`lidar_time_delay` 等关键参数保持一致。若后续 C++ 配置更新，请同步复制或使用 `diff` 校验。
- `r3live_python/photometric_map_path` 推荐指向 C++ 基准生成的 `test.r3live`，Python VIO 会在 photometric 更新前从该文件加载彩色地图；如未配置，可通过 launch 参数或环境变量 `R3LIVE_PHOTO_MAP` 指定。
- 输出目录约定（容器内 `/root/catkin_ws/src/r3live-master` 挂载路径）：
  - `r3live_output_c++`：C++ 全量流程
  - `r3live_output_python`：Python LIO+VIO 全量流程
  - `r3live_output_python_lio`：Python LIO-only 验证
  - `r3live_output_python_vio`：Python VIO-only 验证
- 日志策略：Python 已与 C++ 一致地记录 LIO 迭代快照，并在 VIO/Photometric 更新后追加状态，确保 `lic_lio.log` 行数匹配。
- `record_offline_map` 打开且 VIO 节点运行时，Python 将在日志目录生成 `/rgb_pt.pcd`（含 RGB 的点云，二进制 PCD）与 `test.r3live`（NPZ 格式记录点/颜色/观测次数），以便与 C++ 离线结果对齐。

> 建议在新的 catkin 工作空间中分别部署 C++ 与 Python 版本，保证 bag 与日志输出路径清晰可控。
> 容器内统一使用 `/root/catkin_ws/src/r3live-master/r3live_output_*` 目录；若需持久化到宿主机，请通过挂载将对应目录映射到宿主侧。

## 1. IMU-only 验证

目的：仅对 IMU 预积分/去畸变流程进行对齐，确认 Python 调用的 C++ 算子与原版一致。

步骤：

1. 在 `r3live-master-C++` 内启用 `BUILD_PYTHON_BINDINGS` 后构建，确保生成的 `r3live_core` 已同步至 Python 包。
2. 使用 `tools/check_r3live_core.py` 快速确认绑定可用：
   ```bash
   python tools/check_r3live_core.py
   ```
3. 编写最小化脚本（示例见 `tools/check_r3live_core_bindings.py`）加载 IMU 序列并调用 `ImuProcess.imu_preintegration`，比较输出状态与 C++ 版日志差异。
4. 对比方法：将 C++ 版 `dump_lio_state_to_log` 的 IMU-only 段落与 Python 输出写入两个文件，使用 `tools/compare_logs.py`：
   ```bash
   python tools/compare_logs.py --ref path/to/cpp_imu.log --test path/to/py_imu.log
   ```

判定标准：姿态/位置差异符合计划给出的阈值（姿态角轴 < 0.2°，位置漂移 < 5 cm/100 m）。

## 2. LIO-only 验证

目的：确保 `mapping_node.py` 发布的轨迹、点云地图与 C++ LIO 相符。

步骤：

1. 在 Python 工作空间运行：
   ```bash
   roslaunch r3live_master_python r3live_py_bag.launch \
       config_file:=../r3live-master-python/config/r3live_config.yaml \
       log_dir:=/root/catkin_ws/src/r3live-master/r3live_output_python_lio
   ```
2. 记录 `/aft_mapped_to_init`、`/path`、`/Laser_map` 输出。`LioStateLogger` 会在 `log_dir` 下生成 `lic_lio.log`。
3. 在 C++ 版本使用相同 bag，记录基准 `lic_lio.log`。
4. 使用 `tools/compare_logs.py` 对比两份 `lic_lio.log`，关注残差、姿态、外参等字段：
   ```bash
   python tools/compare_logs.py \
       --ref /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log \
       --test /root/catkin_ws/src/r3live-master/r3live_output_python_lio/lic_lio.log
   ```
   （2025-10-09 记录：已调整 `_log_snapshots` 仅写入 LIO 更新快照；Python 日志额外包含首行“初始快照”且时间列归零，对比时可忽略首行或在脚本中对 C++ 日志减去首帧时间，`tools/compare_logs.py` 即可验证通过。）
5. 可选：将 `/path` 话题转换为轨迹文件（如使用 `evo_traj`）进行可视化对比。

判定标准：轨迹差值在计划阈值内，LIO 残差均值差 < 5%。若差异超阈值，请检查参数映射（`utils/params.py`）与 `lidar_time_delay` 设置。

## 3. VIO 重投影验证

目的：验证 `vio_node.py` 的视觉重投影 ESIKF 输出与 C++ 版一致。Photometric 模块目前仍为待补齐项（见下文），此阶段仅比较重投影 ESIKF。

步骤：

1. 启动 Python 版节点：
   ```bash
   roslaunch r3live_master_python r3live_py_bag.launch \
       run_vio:=true \
       config_file:=../r3live-master-python/config/r3live_config.yaml \
       log_dir:=/root/catkin_ws/src/r3live-master/r3live_output_python_vio
   ```
2. 记录 `/camera_odom`、`/camera_path` 以及内部日志（可扩展 `LioStateLogger` 或自建 VIO logger）。
3. 在 C++ 版运行 `r3live_mapping` 并启用 VIO，采集基准日志（`r3live_vio.cpp` 中 `dump_lio_state_to_log` 输出）。
4. 使用 `tools/compare_logs.py` 或自定义脚本比较姿态、位置、外参、时间偏移增量等字段。
5. 若需要像素级评估，可将 `/camera_odom` 与视觉前端跟踪结果导出，使用 OpenCV/NumPy 计算重投影误差。

判定标准：位置/姿态误差满足计划阈值；重投影 RMSE 差 < 0.2 像素。若超出，请确认 `tracks` 数据是否包含足够的世界点、光流配置与 C++ 保持一致。

## 4. Photometric 与在线标定

- C++ 绑定：`r3live_core.vio_photometric_step` 与 `PhotometricHandle` 已暴露到 Python，实现与原版一致的光度迭代流程。
- 彩色地图：`VioNode` 在启动时会根据 `r3live_python/photometric_map_path`（或 `photometric_map_path` launch 参数 / `R3LIVE_PHOTO_MAP` 环境变量）加载 C++ 导出的 `test.r3live`，提供 photometric 帧到地图的颜色。若路径缺失，则回退为运行期观测颜色。
- 资源配置：`Global_map` 在 C++ 端通过 `r3live_common/rgb_map_prealloc_points` 控制预分配规模（默认 8–16 M 条自动调节），Python 端加载 `.npz` 时按 `photometric_map_batch_size`（默认 2×10^5）分批写入并及时释放临时数组，可在内存受限容器中稳定运行。
- 日志与验证：仍需在 `cost_time_logger.log` 中关注 `Vio_f2m` 分量，与 C++ 侧耗时比对，后续可根据数据量设置专门的 photometric 误差指标。
- 2025-10-10 起新增 `GlobalMapHandle` 绑定：Python VIO 会在 `record_offline_map=true` 时初始化 C++ `Global_map`，可直接加载 `.r3live/.npz` 彩色地图并在 photometric 更新阶段写回；收敛后通过 `export_arrays`/`save_pcd` 在 `log_dir` 下生成与 C++ 相同密度的 `test.r3live`（NPZ）与 `rgb_pt.pcd`。
- 2025-10-10（`degenerate_seq_01.bag`）验证结论：
  - Python Photometric 导出的 `test.r3live` 当前包含 770 个点，颜色均值约 `[93.11, 93.51, 88.50]`，标准差 `[86.32, 82.53, 78.28]`；C++ 基准彩色地图约 3,358,439 点，颜色均值 `[128.01, 122.33, 117.22]`。最近邻颜色对比显示平均差 `≈2.25`、最大差 `≈342.98`，少数 outlier 仍需关注。根因在于 Python 端仅记录 Photometric 测量阶段的稀疏 track，并按 track id 覆盖，无法累积成稠密彩色地图；而 C++ 离线地图将 LiDAR 彩色点逐帧融合。当前版本引入 `GlobalMapHandle` 后，Python 侧可加载/复用 C++ 彩色地图并在运行中更新颜色；若要完全独立生成稠密结果，仍需后续扩展插值/渲染逻辑。
  - `cost_time_logger.log` 中 `Vio_f2m` 分量位于 63–147 ms，符合预期的 Photometric 计算开销。
  - `tools/compare_logs.py` 显示在线标定差异：`cam_intr_fx ≈ 0.0258`、`cam_intr_fy ≈ 0.0116`、`cam_intr_cx ≈ 0.0478`、`cam_intr_cy ≈ 0.0255`、`td_ext_i2c ≈ 0.00354 s`（均满足阶段验收阈值）。

## 5. 验证结果记录

- 建议在 `docs/validation_results/` 下新增实验记录（轨迹图、误差表、命令行输出）。
- 在提交前检查：
  - `tools/compare_logs.py` 输出的平均绝对误差矩阵。
  - ROS 日志中是否存在数值异常（NaN/Inf）。
  - 发布话题的时间戳/帧率是否与 C++ 一致。

## 6. 常见问题排查

| 症状 | 可能原因 | 排查建议 |
| ---- | -------- | -------- |
| `lidar_time_delay` 导致轨迹漂移 | 参数未在 Python 节点中生效 | 确认 `mapping_node.py` 已减去该延时；校验 rosparam |
| `/Laser_map` 不发布 | `publish_feature_map` 默认关闭 | 在 launch 中显式设置 `<param name="publish_feature_map" value="true"/>` |
| VIO 日志缺失 | 未启用 `run_vio` 或 Photometric 未实现 | 检查 launch 参数；若仅运行 ESIKF，可忽略 Photometric 提示 |

### LIO 日志对齐常见陷阱

- **日志路径未展开**：如仍沿用 `~/...` 写日志，容器/宿主差异可能导致读写失败。推荐直接使用本文约定的绝对路径（`/root/catkin_ws/src/r3live-master/r3live_output_*`），或统一通过 `Path(path).expanduser()` 展开后再读写。
- **日志行数差异巨大**：若 C++ 版 `lic_lio.log` 有 ~3400 行而 Python 版不足千行，说明 Python 节点在 rosbag 未播完前就退出。启动 Python 节点后，等待所有话题 `ready` 再播放 bag，并让 rosbag 播放到结束；必要时使用 `rosbag play --pause --clock` 统一流程。
- **采样频率不一致**：C++ LIO 每处理一次激光帧都会写入一行状态（示例 `1/c++_lic_lio.log` 共 4 971 行），而 Python 端目前仅在滤波更新后追加日志（示例 `1/python_lic_lio.log` 仅 924 行），直接输入 `tools/compare_logs.py` 会因时间点错位在姿态/位置列产生数百量级误差。临时应对方案有二：① 调整 Python `LioStateLogger` 写入时机，使其与 C++ 相同频率记录；② 在对比脚本中先将双方时间列各自减去首值，并按共享时间戳（例如关键帧或固定下采样）重采样后再计算差值。本指引后续会同步首选方案的落地进展。
- **首帧时间错位**：对比 `time_rel` 第一行时，C++ 和 Python 相差 ~0.2 s，说明 `first_imu_time` 捕获的起点不同。建议在 `cb_imu` 中增加诊断日志，并确保在 IMU 缓冲填满后再开始处理 LiDAR 数据。
- **前几帧全零**：Python 版日志若前两帧状态全为 0，说明 `LioStateLogger.write` 过早写入了初始化值。可以只在 `update_with_lidar` 成功返回后写日志，或要求 `self._log_lines > 0` 时再输出。
- **末尾状态发散**：若 Python 末帧位置/速度已爆炸（例如 -129/176/-976），同时对角协方差达到 `1e4`，说明滤波器持续缺失 IMU 数据或时间同步失败。确认 `imu_seq` 是否在处理过程中被频繁清空，必要时增加 `len(imu_seq)` 监控。
- **在线内参差异**：C++ 日志若记录 cam_intr_* ≈ 431/320/259，而 Python 保持标定值 863/640/518，误差约 400。若阶段验证不需要在线标定，可在配置中将 `r3live_common/estimate_intrinsic` 设为 `0`，排除该变量对比差异。

#### 排查流程与命令示例

1. **确认 bag 与挂载路径正确**
   ```bash
   rosbag info /root/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag
   ls -lh /root/catkin_ws/src/r3live-master/r3live_output_c++ /root/catkin_ws/src/r3live-master/r3live_output_python
   ```
   若上述命令返回宿主侧同步文件，说明挂载正常。

2. **验证 Python 日志输出路径是否展开**
   ```bash
   python - <<'PY'
from pathlib import Path
print(Path('/root/catkin_ws/src/r3live-master/r3live_output_python/lic_lio.log'))
PY
   ls -lh /root/catkin_ws/src/r3live-master/r3live_output_python
   ```
   确认 `expanduser()` 后路径位于 `/root/...`，并检查目录内是否已生成日志。

3. **按标准流程启动 Python 节点并播放 bag**
   ```bash
   roslaunch r3live_master_python r3live_py_bag.launch \
       config_file:=/root/catkin_ws/src/r3live-master/r3live-master-python/config/r3live_config.yaml \
       log_dir:=/root/catkin_ws/src/r3live-master/r3live_output_python
   # 另开终端
   rosbag play --clock --pause \
       /root/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag
   ```
   待节点打印初始化完成后在第二个终端按空格解除暂停，让 bag 播放到结束。

4. **核对 Python 与 C++ 日志行数与首尾帧**
   ```bash
   wc -l /root/catkin_ws/src/r3live-master/r3live_output_python/lic_lio.log
   head -n 3 /root/catkin_ws/src/r3live-master/r3live_output_python/lic_lio.log
   tail -n 3 /root/catkin_ws/src/r3live-master/r3live_output_python/lic_lio.log
   wc -l /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log
   head -n 3 /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log
   tail -n 3 /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log
   ```
   理想情况下两份日志行数接近，首帧 `time_rel` 差值 < 50 ms，末尾姿态/位置亦应同量级。

5. **抽样比较日志并定位漂移字段**
   ```bash
   python tools/compare_logs.py \
       --ref /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log \
       --test /root/catkin_ws/src/r3live-master/r3live_output_python/lic_lio.log \
       --head 5 --tail 5
   ```
   通过 `--head/--tail` 快速查看起止行差异，必要时自定义 `--columns` 聚焦关键字段。

6. **检查 IMU 起始时间与缓冲**
   ```bash
   rg "first_imu_time" -n mapping_node.py
   ```
   在 `cb_imu` 里加入 `rospy.loginfo(f"first_imu_time={self.first_imu_time:.6f}, imu_seq={len(self.imu_queue)}")`，重新运行第 3 步流程，观察控制台输出是否与 C++ 一致。

7. **确认 `imu_seq` 未被过度清空**
   ```bash
   rg "imu_seq" -n mapping_node.py
   ```
   在 `process_pointcloud` 前后插入日志 `rospy.logwarn(f"imu_seq len={len(self.imu_queue)}")`，验证每帧处理时队列是否充足。若多次出现 0，可调大 IMU 缓冲或延迟处理。

8. **定位初始化阶段的零状态写入**
   ```bash
   rg "LioStateLogger" -n r3live_master_python
   ```
   仅在 `update_with_lidar` 返回 `True` 后调用 `logger.write(state)`。如果需要验证，可暂时打印 `self._log_lines` 并确保首条日志非全零。

9. **排除在线内参导致的差异**
   ```bash
   rosparam set /r3live/config/r3live_common/estimate_intrinsic 0
   ```
   或直接在配置 YAML 中设置为 `0`，再次重复第 3~5 步，确认 cam_intr_* 是否保持标定值。

10. **复核滤波器数值稳定性**
    ```bash
    python tools/compare_logs.py \
        --ref /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log \
        --test /root/catkin_ws/src/r3live-master/r3live_output_python/lic_lio.log
    ```
    脚本默认输出逐列平均绝对误差；若发现协方差列偏大，可在 Python 端增加 `numpy.isnan`/`numpy.isfinite` 检查，阻止异常值写入后再次对比。

---

完成以上步骤后，请在合并请求/提交说明中附带对齐结果摘要及关键命令，确保迁移验收流程闭环。
