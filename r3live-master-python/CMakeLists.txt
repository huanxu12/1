cmake_minimum_required(VERSION 3.0.2)
project(r3live_master_python)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  nav_msgs
  cv_bridge
)

catkin_python_setup()

catkin_package()

### Python 扩展模块（pybind11）
# r3live_core 模块由 C++ 子项目构建并复制到 Python 包路径，这里仅做检查。
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 QUIET)

if(TARGET r3live_core)
  message(STATUS "r3live_core already provided upstream; skipping local build")
elseif(pybind11_FOUND)
  message(WARNING "pybind11 可用，但首选在 r3live (C++) 包中构建 r3live_core；若确需本地构建，请手动调整 CMake")
else()
  message(STATUS "pybind11 未找到，跳过本地 r3live_core 构建")
endif()

install(PROGRAMS
  scripts/run_mapping_node.py
  scripts/run_vio_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY r3live_py/
  DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}/r3live_py
  USE_SOURCE_PERMISSIONS
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
