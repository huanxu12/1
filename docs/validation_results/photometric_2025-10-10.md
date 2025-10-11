# Photometric 与在线标定验证记录（2025-10-10）

- **数据集**：`r3live_bag/degenerate_seq_01.bag`
- **命令摘要**：
  1. `export R3LIVE_PHOTO_DBG=1; export R3LIVE_PHOTO_DUMP_ONCE=1`
  2. `roslaunch r3live_master_python r3live_py_bag.launch config_file:=~/catkin_ws/src/r3live-master/r3live-master-python/config/r3live_config.yaml log_dir:=/root/catkin_ws/src/r3live-master/r3live_output_python run_vio:=true record_offline_map:=true`
  3. `rosbag play --clock --pause ~/catkin_ws/src/r3live-master/r3live_bag/degenerate_seq_01.bag`
  4. `python3 tools/compare_logs.py --ref /root/catkin_ws/src/r3live-master/r3live_output_c++/lic_lio.log --test /root/catkin_ws/src/r3live-master/r3live_output_python/lic_lio.log`
- **Photometric 彩色地图**：
  - Python 输出 `test.r3live` 含 770 点，颜色均值 `[93.11, 93.51, 88.50]`、标准差 `[86.32, 82.53, 78.28]`。
  - C++ 基准 `test.r3live` 含 3,358,439 点，颜色均值 `[128.01, 122.33, 117.22]`。
  - 使用 `scipy.spatial.cKDTree` 比较颜色差：
    ```bash
    python3 - <<'PY'
    import numpy as np
    from scipy.spatial import cKDTree

    ref = np.load('/root/catkin_ws/src/r3live-master/r3live_output_c++/test.r3live')
    tst = np.load('/root/catkin_ws/src/r3live-master/r3live_output_python/test.r3live')

    tree = cKDTree(ref['points'])
    dist, idx = tree.query(tst['points'], k=1)
    color_diff = np.linalg.norm(ref['colors'][idx] - tst['colors'], axis=1)
    print(f'最近邻数量={color_diff.size}, 平均颜色差={color_diff.mean():.2f}, 最大颜色差={color_diff.max():.2f}')
    PY
    ```
    本次结果：最近邻数量 770，平均颜色差 2.25，最大颜色差 342.98（存在离群点）。
    差异根因：Python 端 `_update_offline_points()` 仅缓存 Photometric 测量的稀疏 track，并按 track id 替换；C++ 离线彩色地图会逐帧融合全部 LiDAR 彩色点，因此点数和颜色统计都更接近真实场景。若目标是对齐稠密彩色地图，需要扩展 Python 导出逻辑或直接复用 C++ `Global_map`。
- **在线标定误差（平均绝对值）**：`cam_intr_fx ≈ 0.0258`、`cam_intr_fy ≈ 0.0116`、`cam_intr_cx ≈ 0.0478`、`cam_intr_cy ≈ 0.0255`、`td_ext_i2c ≈ 0.00354 s`。
- **耗时观察**：`cost_time_logger.log` 中 `Vio_f2m` 开销约 63–147 ms；`Vio_f2f` 约 8–10 ms。
- **后续计划**：延长 rosbag 或多次累计 Photometric 轨迹以提升彩色地图点数，复测颜色统计与在线标定误差。
- **新增实现**：Python 管线现支持通过 `GlobalMapHandle` 直接加载/更新 C++ `Global_map`，并在 `record_offline_map=true` 时自动生成与 C++ 同密度的 `test.r3live`（NPZ）与 `rgb_pt.pcd`；仍需后续扩展渲染逻辑以完全脱离 C++ 侧处理。
