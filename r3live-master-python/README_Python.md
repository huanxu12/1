 # R3LIVE Python 编排移植（骨架）

 本目录包含基于“Python 编排 + C++ 算子（r3live_core）”的移植骨架代码。

 - 核心思想：Python 负责 ROS I/O、缓冲与同步、任务编排；数值密集逻辑由 C++ 通过 pybind11 暴露的模块 `r3live_core` 提供。
 - 兼容性：数据契约与接口稳定，便于未来替换为 Transformer++ MoE 等实现。

 ## 目录说明

 - `r3live_py/core/`：接口与数据契约、注册器
 - `r3live_py/modules/classic/`：经典 ESIKF 实现（Python 壳，调用 r3live_core）
 - `r3live_py/utils/`：参数加载、ROS 消息与 numpy/图像互转
 - `r3live_py/nodes/`：ROS 节点（LIO、VIO）模板

 ## 运行前置

- 需要已构建并可导入的 `r3live_core` Python 扩展模块（C++ 侧构建产物）。
- 依赖：`rospy`, `numpy`, `opencv-python`, `PyYAML`, `sensor_msgs`, `cv_bridge`。

## 注意

- 本目录提供骨架代码，部分实现依赖 `r3live_core`。在 C++ 模块就绪后，按节点模板填充参数与话题即可运行。

---

## 在 Conda 虚拟环境中构建与集成（推荐）

以下步骤需用户在本机执行（示例环境：Windows PowerShell 或 Linux Bash）：

1) 激活虚拟环境（由你提供）：

   - PowerShell: `conda activate mytest`
   - Bash: `source activate mytest` 或 `conda activate mytest`

2) 安装构建依赖（任选其一）

   - Conda 方式：`conda install -c conda-forge pybind11 python`（若缺失）
   - Pip 方式：`pip install pybind11`

3) 优先路径：进入 `r3live-master-C++` 并执行 `catkin_make`（或相同的 catkin 构建流程）。构建完成后，`r3live_core` 会被自动复制到 Python 目录 `../r3live-master-python/r3live_py/`。

   - 若处于旧构建产物或希望手动同步，也可使用脚本：

     ```
     python tools/find_and_copy_r3live_core.py --search-root ../r3live-master-C++ --dest .
     ```

     该脚本会在 `r3live-master-C++` 下搜索 `r3live_core.*(.so/.pyd)`，并复制到本目录以便导入。

4) 备选路径：在本仓构建占位模块（仅用于打通 Python 编排流程，非真实算法）：

   - 在 catkin 工作空间中执行 `catkin_make`（需 pybind11 已就绪），将生成的 `r3live_core` 放入包的安装目录。

5) 运行节点（示例）

   ```
   roslaunch r3live_master_python r3live_py_bag.launch config_file:=../r3live-master-C++/config/r3live_config.yaml
   ```
