# R3LIVE Python 迁移环境与验证速览

## 1. 基础环境
- 系统：Ubuntu 20.04（容器）
- ROS 工作空间：`~/catkin_ws`
- Python 3.8，已安装 `pybind11`、`opencv-python` 等依赖

## 2. 仓库与路径
- C++ 主仓：`~/catkin_ws/src/r3live-master`
- Python 编排代码：与宿主机同步挂载在上述目录（容器与宿主实时同步）
- Livox 驱动：`~/catkin_ws/src/livox_ros_driver`
- 输出目录（容器内挂载的仓库路径）：
  - `/root/catkin_ws/src/r3live-master/r3live_output_c++`：C++ 全量流程
  - `/root/catkin_ws/src/r3live-master/r3live_output_python`：Python 全量流程
  - `/root/catkin_ws/src/r3live-master/r3live_output_python_lio`：Python LIO-only 验证
  - `/root/catkin_ws/src/r3live-master/r3live_output_python_vio`：Python VIO-only 验证
  建议提前创建这些目录，方便与宿主机同步。
- Python 运行默认读取 `~/catkin_ws/src/r3live-master/r3live-master-python/config/r3live_config.yaml`；该文件已与 `r3live-master-C++/config/r3live_config.yaml` 同步，`max_iteration`、`lidar_time_delay` 等关键参数保持一致。若 C++ 配置有改动，请同步更新此文件并记录版本。

## 3. 数据包（bag）概况
```
路径  : /root/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag
时长  : 85 s (1:25)
消息数: 20044
主要话题:
  /camera/image_color  sensor_msgs/Image          1713
  /livox/imu           sensor_msgs/Imu            17474
  /livox/lidar         livox_ros_driver/CustomMsg 857
```

## 4. 编译与同步 r3live_core
```bash
cd ~/catkin_ws
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash

# 确认 Python 扩展已更新
python3 - <<'PY'
import r3live_core
print('r3live_core ->', r3live_core.__file__)
PY
```

## 5. C++ 基准运行（生成彩色地图与日志）
1. 终端 A：
   ```bash
   source ~/catkin_ws/devel/setup.bash
   roslaunch r3live r3live_bag.launch \
       map_output_dir:=/root/catkin_ws/src/r3live-master/r3live_output_c++
   ```
2. 终端 B（等待节点 ready 后执行）：
   ```bash
   rosbag play --clock --pause \
       ~/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag
   ```
   按空格开始播放，播放完毕后停止两个终端。
3. 校验输出：`ls -lh /root/catkin_ws/src/r3live-master/r3live_output_c++`
4. 如需为 Python 固定初始状态，可在另一终端运行：
   ```bash
   python3 ~/catkin_ws/src/r3live-master/r3live-master-python/tools/auto_copy_init_log.py \
       --src /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log \
       --dst /root/catkin_ws/src/r3live-master/baseline/lic_lio_init.log
   ```
   脚本会等待 C++ 日志稳定后自动复制到 `baseline/lic_lio_init.log`，可加 `--continuous` 监听多次更新。
   复制完成后，请在 `r3live-master-python/config/r3live_config.yaml`（或通过环境变量 `R3LIVE_INITIAL_STATE_LOG`）将 `initial_state_log` 指向 `~/catkin_ws/src/r3live-master/baseline/lic_lio_init.log`，避免后续再启动 C++ 节点时把基准日志清空。

## 6. Python 版对齐流程
0. **启动 C++ 基准节点**（确保彩色地图与点云前端已发布）：
   ```bash
   source ~/catkin_ws/devel/setup.bash
   roslaunch r3live r3live_bag.launch \
       map_output_dir:=/root/catkin_ws/src/r3live-master/r3live_output_c++_frontend \
       rviz:=1
   ```
   > 当 C++ 节点再次启动时会重建 `map_output_dir` 下的日志文件。运行 Python 流程时请改用独立的前端输出目录（例如上例的 `r3live_output_c++_frontend`），以免覆盖已经复制到 `baseline/` 中的基准 `lic_lio.log`。
1. 终端 A：
   ```bash
   source ~/catkin_ws/devel/setup.bash
   roslaunch r3live_master_python r3live_py_bag.launch \
       config_file:=~/catkin_ws/src/r3live-master/r3live-master-python/config/r3live_config.yaml \
       log_dir:=/root/catkin_ws/src/r3live-master/r3live_output_python \
       run_vio:=true
   ```
2. 终端 B：
   ```bash
   rosbag play --clock --pause \
       ~/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag
   ```
3. 播放结束后检查：`ls -lh /root/catkin_ws/src/r3live-master/r3live_output_python`

## 7. 日志对比命令
```bash
cd ~/catkin_ws/src/r3live-master/r3live-master-python
python3 tools/compare_logs.py \
    --ref /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log \
    --test /root/catkin_ws/src/r3live-master/r3live_output_python/lic_lio.log
```

## 8. 待办与风险
- 内存预留策略（2025-10-12 更新）：`Global_map` 通过 `r3live_common/rgb_map_prealloc_points` 控制预分配规模，默认按可用内存压缩至 5–16 M 条（≈0.04–0.13 GiB），遇到 `std::bad_alloc` 会自动退回 1 M 条或直接跳过预留。修改后需重新 `catkin_make` 并确认启动日志包含 “Global_map pre-allocate … entries (detected RAM … GB).”
- 控制面板自适应：若 `DISPLAY` 未设置，`r3live_vio` 会自动禁用 OpenCV 控制面板窗口（代码位于 `r3live-master-C++/r3live/src/r3live_vio.cpp`），避免在无头容器中触发 `Gtk-WARNING: cannot open display` 进而导致节点退出；如需在图形环境启用，确保 `DISPLAY` 可用或在 launch 中显式设为 `1`。
- 彩色地图接口：Python VIO 会在启动时从 `r3live_python/photometric_map_path` 指定的 `test.r3live` 载入彩色地图，为 `PhotometricHandle` 提供帧到地图颜色；若未配置该路径，则仅缓存运行期观测颜色。
- 问题追踪（2025-10-10）：已记录两类阻塞情况——(1) 彩色地图预留导致的 `std::bad_alloc`，现通过动态 `reserve` 规避；(2) 无头环境下的 GTK/Display 报错，需确保 `r3live_vio` 中的运行时检测逻辑已经编译生效。若再次遇到 `Global_map pre-allocate` 之外的异常或 `Gtk-WARNING` 仍导致节点退出，请在 `/root/.ros/log/<timestamp>/r3live_mapping-*.log` 中确认是否运行的仍是旧版可执行文件，并回到本文档更新状态。
- Photometric 调试：如需导出一次 photometric 测量供离线分析，可在启动 Python 节点前设置 `export R3LIVE_PHOTO_DBG=1`、`export R3LIVE_PHOTO_DUMP_ONCE=1`（或在 launch 中指定 `photo_debug:=true photo_dump_once:=true`），节点会将首个测量写入 `/tmp/photometric_measurement.pkl`，也可通过 `photo_dump_path:=<文件>` 定制输出路径。
- Photometric 彩色地图：`r3live_master_python/r3live_py/nodes/vio_node.py` 支持从 C++ 彩色地图导出的 `test.r3live/npz` 预载颜色。`r3live-master-python/config/r3live_config.yaml` 中已默认指向 `/root/catkin_ws/src/r3live-master/r3live_output_c++/test.r3live`，也可通过 launch 参数或 `R3LIVE_PHOTO_MAP` 覆盖。Python 节点按 `photometric_map_batch_size`（默认 2×10^5）分批写入 `Global_map`，若 C++ 仅生成 `rgb_pt.pcd`，可运行 `python3 tools/convert_photometric_map.py --pcd .../rgb_pt.pcd --output .../test.r3live --overwrite` 转换。
- 2025-10-10 再测：Python Photometric 导出的 `test.r3live` 当前仅包含 770 个点（均值 `[93.11, 93.51, 88.50]`），显著少于 C++ 彩色地图 ~3.36M 点；与基准最近邻颜色对比的平均差约 2.25，最大差约 342.98（存在少数离群点）。核心原因是 Python 端 `_update_offline_points()` 仅缓存 Photometric 测量中的稀疏 track，并按 track id 覆盖累积；C++ 离线彩色地图则会把整幅 LiDAR 彩色点逐帧融合保存，因而点数远多于 Python 版本。如需对齐密度，需要扩展 Python 导出逻辑或复用 C++ `Global_map` 结果，`cost_time_logger.log` 中 `Vio_f2m` 耗时约 63–147 ms，可作为离线导出前的性能参考。
- 2025-10-10 新增：Python 现通过 `r3live_core.GlobalMapHandle` 复用 C++ `Global_map`。在 `record_offline_map=true` 时会加载 `photometric_map_path` 指定的 `.r3live/.npz` 彩色地图，并在 photometric 更新阶段写回颜色；收敛后调用 `export_arrays` 与 `save_pcd` 在 `log_dir` 生成与 C++ 同密度的 `test.r3live`（NPZ）与 `rgb_pt.pcd`。若需完全依赖 Python 构建稠密彩色图，仍需后续扩展渲染/插值逻辑。
- 阶段 3/4 验证记录：待在 ROS 环境完整跑通后，将误差统计和图表整理到 `docs/validation_results/`。
- 阶段 1/2（IMU/LIO）已完成：2025-10-09 实测确认 Python `lic_lio.log` 与 C++ 日志逐项一致（需在对比脚本内忽略首行或归零时间）；阶段 3/4（VIO、Photometric）仍待补充完整验证记录。
- 若 C++ 侧代码更新，请重走步骤 4–6 以刷新 `.so` 和日志。
- 点云前端来源：bag 中仅包含 `/livox/lidar`（CustomMsg），Python 节点订阅 `/laser_cloud_flat`。需在播放前并行启动 C++ 前端：
  ```bash
  source ~/catkin_ws/devel/setup.bash
  roslaunch r3live r3live_bag.launch \
      map_output_dir:=/root/catkin_ws/src/r3live-master/r3live_output_c++_frontend \
      rviz:=1
  ```
  保持该节点运行时再播放 bag，或提前用前端离线生成包含 `/laser_cloud_flat` 的 bag。

> 如有新脚本或验证方式，请更新本文档保持同步。

## 9. 差异排查流程（LIO-only 起步）
1. **准备干净输出目录**
   ```bash
   rm -rf /root/catkin_ws/src/r3live-master/r3live_output_python_lio
   mkdir -p /root/catkin_ws/src/r3live-master/r3live_output_python_lio
   ```

2. **仅启动 Python LIO（关闭 VIO）**
   ```bash
   source ~/catkin_ws/devel/setup.bash
   roslaunch r3live_master_python r3live_py_bag.launch \
       config_file:=/root/catkin_ws/src/r3live-master/r3live-master-python/config/r3live_config.yaml \
       log_dir:=/root/catkin_ws/src/r3live-master/r3live_output_python_lio \
       run_vio:=false
   ```
   并确保前端节点已在另一终端运行（参照第 8 节）。

3. **播放 bag 并等待结束**
   ```bash
   source ~/catkin_ws/devel/setup.bash
   rosbag play --clock --pause \
       /root/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag
   ```
   播放完成后，Python 日志应写入 `/root/catkin_ws/src/r3live-master/r3live_output_python_lio/lic_lio.log`。

4. **与 C++ 基准对比**
   ```bash
   cd ~/catkin_ws/src/r3live-master/r3live-master-python
python3 tools/compare_logs.py \
       --ref /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log \
       --test /root/catkin_ws/src/r3live-master/r3live_output_python_lio/lic_lio.log
   ```
   若误差仍大，继续以下步骤定位。
   > 2025-10-09 记录：已调整 `_log_snapshots` 仅保留 LIO 更新后的快照，Python 日志与 C++ 逐项一致；仍需注意 Python 会额外输出一行“初始快照”，且时间列已归零。运行 `compare_logs.py` 前可先剔除首行或在脚本里减去首帧时间，避免时间轴差异影响判断。

5. **检查特定列差异（示例脚本）**
   ```bash
   python3 - <<'PY'
   import numpy as np
   ref = np.loadtxt('/root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log')
   tst = np.loadtxt('/root/catkin_ws/src/r3live-master/r3live_output_python_lio/lic_lio.log')
   n = min(len(ref), len(tst))
   cols = [0, 5, 6, 7]  # 根据关注的字段调整列号
   diff = np.abs(ref[:n, cols] - tst[:n, cols])
   print('mean abs:', diff.mean(axis=0))
   print('max abs :', diff.max(axis=0))
   print('first row diff:', diff[0])
   PY
   ```
   根据列号逐项定位偏离最严重的字段。

6. **比对首尾行**
   ```bash
   head -n 5 /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log
   head -n 5 /root/catkin_ws/src/r3live-master/r3live_output_python_lio/lic_lio.log
   tail -n 5 /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log
   tail -n 5 /root/catkin_ws/src/r3live-master/r3live_output_python_lio/lic_lio.log
   ```
   确认起止时间是否一致、是否存在异常（例如全零行、时间跳跃）。

7. **验证输入话题**（运行节点时另开终端执行）：
   ```bash
   rostopic echo -n1 /laser_cloud_flat
   rostopic echo -n1 /livox/imu
   ```
   确认 Python 节点实际收到点云与 IMU 数据。

8. **如 LIO 对齐正常，再启用 VIO/Photometric**
   - 重新运行第 6 节命令（`run_vio:=true`），重复对比。
   - 如差异集中在视觉相关字段，再聚焦 `tracks`、图像时间同步等模块。

9. **Python 初始状态自动对齐 C++ 首帧**
   - `make_initial_state` 现会尝试从 C++ 侧导出的 `lic_lio.log` 首行载入姿态、速度、偏置等，若配置缺失才退回默认零状态。
  - 推荐在 YAML 增加段落指向已备份的基准日志（相对/绝对路径均可）；复用上文脚本后，默认备份位于 `/root/catkin_ws/src/r3live-master/baseline/lic_lio_init.log`：
     ```yaml
     r3live_python:
      initial_state_log: /root/catkin_ws/src/r3live-master/baseline/lic_lio_init.log
     ```
    如未配置，也可通过环境变量 `R3LIVE_INITIAL_STATE_LOG` 覆盖，或在其它目录输出时同步修改此设置。
   - 日志列顺序与 C++ `dump_lio_state_to_log` 保持一致；载入成功后会在终端输出提示，可直接跑第 9 节流程验证误差是否降至个位米。

10. **快速打印 LioParams 映射值**
    ```bash
    python3 - <<'PY'
    from r3live_py.utils.params import load_yaml_params, map_to_lio_params

    cfg = load_yaml_params('/root/catkin_ws/src/r3live-master/r3live-master-C++/config/r3live_config.yaml')
    params = map_to_lio_params(cfg)
    fields = [
        'lio_update_point_step', 'max_iteration', 'lidar_time_delay',
        'filter_size_map', 'fov_degree', 'voxel_downsample_size_surf',
        'voxel_downsample_size_axis_z', 'cube_side_length',
        'maximum_pt_kdtree_dis', 'maximum_residual', 'planar_check_threshold',
        'long_range_point_dis', 'publish_feature_map', 'enable_fov_check',
        'enable_downsample'
    ]
    for name in fields:
        print(f"{name} = {getattr(params, name)}")
    PY
    ```
    核对输出是否与 YAML/ C++ 运行时一致，有差异则更新 `map_to_lio_params`。

11. **记录排查结果**
    - 建议把首帧截图、参数打印、对比脚本输出等附在 `docs/validation_results/` 下，方便后续参考。
    - 当前已确认：
      - Python 节点默认会读取 `initial_state_log` 并对齐 C++ 首帧，若缺省将回退至零初始值（需关注提示日志）。
- `mapping_node` 已改为将点云时间戳视作扫描起始时间，统一与 C++ 侧的曲率时长展开逻辑。
- IMU 话题 `/livox/imu` 数据可正常读取，`rostopic echo` 时间戳递增。
- `max_iteration` 默认提升至 4，与 C++ 基准一致；Python 会在日志中写入全部迭代快照并附加 VIO/photometric 更新，日志行数应与 C++ 保持同量级。
- Python 节点额外生成 `lic_lio_costtime.log` 与 `cost_time_logger.log`，记录 LIO 帧耗时与 VIO 各阶段开销，命名与 C++ 保持一致。
- 当 `record_offline_map` 为真且 VIO 节点处于运行状态时，会在 `log_dir` 下生成 `/rgb_pt.pcd`（二进制 PCD 含 RGB）与 `test.r3live`（NumPy NPZ 存储点、颜色、观测次数），便于离线对齐；2025-01 更新：`r3live_py_vio` 在 photometric 更新后已主动调用 `_update_offline_points`，保证运行结束时一定导出彩色地图。
- **排查日志未对齐/耗时缺失时建议流程**
  1. 重新编译并刷新环境：
     ```bash
     cd ~/catkin_ws
     catkin_make -DCMAKE_BUILD_TYPE=Release
     source devel/setup.bash
     ```
     确认 Python 绑定路径：
     ```bash
     python3 - <<'PY'
     import r3live_core
     print('r3live_core ->', r3live_core.__file__)
     PY
     ```
  2. 清理输出目录（保持仓库挂载路径）：
     ```bash
     base=/root/catkin_ws/src/r3live-master
     rm -rf $base/r3live_output_c++/* \
            $base/r3live_output_python/* \
            $base/r3live_output_python_lio/* \
            $base/r3live_output_python_vio/*
     ```
  3. 生成 C++ 基准：
     ```bash
     source ~/catkin_ws/devel/setup.bash
     roslaunch r3live r3live_bag.launch \
         map_output_dir:=$base/r3live_output_c++ \
         rviz:=0
     ```
     另开终端播放 bag：
     ```bash
     source ~/catkin_ws/devel/setup.bash
     rosbag play --clock --pause \
         ~/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag
     ```
     播放结束后检查：
     ```bash
     ls -lh $base/r3live_output_c++
     ```
  4. Python LIO-only 验证（保持 C++ 前端运行）：
     ```bash
     source ~/catkin_ws/devel/setup.bash
     roslaunch r3live_master_python r3live_py_bag.launch \
         config_file:=~/catkin_ws/src/r3live-master/r3live-master-python/config/r3live_config.yaml \
         log_dir:=$base/r3live_output_python_lio \
         run_vio:=false
     ```
     播放 bag，结束后：
     ```bash
     ls -lh $base/r3live_output_python_lio
     ```
  5. Python 全量（LIO+VIO）与 VIO-only：
     ```bash
     # LIO+VIO
     roslaunch r3live_master_python r3live_py_bag.launch \
         config_file:=~/catkin_ws/src/r3live-master/r3live-master-python/config/r3live_config.yaml \
         log_dir:=$base/r3live_output_python \
         run_vio:=true

     # VIO-only（如需）
     roslaunch r3live_master_python r3live_py_bag.launch \
         config_file:=~/catkin_ws/src/r3live-master/r3live-master-python/config/r3live_config.yaml \
         log_dir:=$base/r3live_output_python_vio \
         run_vio:=true \
         run_lio:=false
     ```
  6. 量化对比：
     ```bash
     cd ~/catkin_ws/src/r3live-master/r3live-master-python
     python3 tools/compare_logs.py \
         --ref $base/r3live_output_c++/lic_lio.log \
         --test $base/r3live_output_python_lio/lic_lio.log
     ```
     检查平均写入数：
     ```bash
     python3 - <<'PY'
     import numpy as np, collections, pathlib as pl
     base = pl.Path('/root/catkin_ws/src/r3live-master')
     def counter(path):
         data = np.loadtxt(path)
         return collections.Counter(data[:,0])
     ref = counter(base/'r3live_output_c++/lic_lio.log')
     tst = counter(base/'r3live_output_python/lic_lio.log')
     print('C++ 平均条数/帧:', sum(ref.values())/len(ref))
     print('Py  平均条数/帧:', sum(tst.values())/len(tst))
     PY
     ```
     对比耗时：
     ```bash
     tail $base/r3live_output_c++/lic_lio_costtime.log
     tail $base/r3live_output_python/lic_lio_costtime.log
     tail $base/r3live_output_c++/cost_time_logger.log
     tail $base/r3live_output_python/cost_time_logger.log
     ```
     若启用离线地图导出：
     ```bash
     python3 - <<'PY'
     import numpy as np
     base = '/root/catkin_ws/src/r3live-master/r3live_output_python'
     data = np.load(f'{base}/test.r3live')
     print('points', data['points'].shape, 'colors', data['colors'].shape, 'views', data['views'].shape)
     PY
     ```
  7. 根据对比结果定位差异：
     - 若 `lic_lio.log` 偏差大，检查初始状态、IMU 对齐与参数配置。
     - 耗时字段缺失时，确认日志文件是否写入、节点是否调用 `_record_costs`。
- 彩色地图差异大，可比对 `test.r3live` 与 `rgb_pt.pcd` 的点云颜色和数量。

## 回归与部署计划（2025-01-19）

- **验证结论归档**：已在 `r3live-master-python/docs/R3LIVE_Python_Verification_Guide_CN.md` 新增“最新验证结论”小节，记录 LIO/VIO 对齐结果与首帧时间偏移处理方式，后续若再次复测请在同节补充日期与差异。
- **提交前检查**：本次代码差异仅在 `r3live-master-python/launch/r3live_py_bag.launch` 中默认开启 `record_offline_map`。准备合并请求时需在描述中注明原因（保持 Python 产物与 C++ 一致）以及时间戳归零差异的说明，避免评审误认。
- **全流程回归**：完成代码审查前至少跑通一次全量流程：`roslaunch r3live_master_python r3live_py_bag.launch run_vio:=true log_dir:=...`，播放 `degenerate_seq_01.bag`，结束后执行 `tools/compare_logs.py` 比较 `lic_lio.log`、`lic_lio_costtime.log`，并确认 `rgb_pt.pcd`、`test.r3live` 已生成且点数与 C++ 相符。
- **部署计划**：
  1. 若以 Docker 分发，更新镜像内 `/root/catkin_ws/src/r3live-master` 目录并重建镜像标签（建议 `r3live-python:v2025.01`），启动脚本沿用 `roslaunch r3live_master_python r3live_py_bag.launch`；
  2. 若以 ROS 包发布，确保 `package.xml` 与 `CMakeLists.txt` 无需额外改动，仅在内部发布说明中注明新增的 `record_offline_map` 默认值；
  3. 运维手册需同步记录新增输出文件（`rgb_pt.pcd`, `test.r3live`）的生成位置及体积，便于上线后监控磁盘占用。
