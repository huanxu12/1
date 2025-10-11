cmake_minimum_required(VERSION 3.15)
project(r3live LANGUAGES CXX)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_PYTHON_BINDINGS "Build the r3live_core pybind11 module" ON)

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

find_package(Boost REQUIRED COMPONENTS filesystem iostreams program_options system serialization)
if(Boost_FOUND)
    include_directories(${Boost_INCLUDE_DIRS})
    link_directories(${Boost_LIBRARY_DIRS})
endif()

find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    geometry_msgs
    nav_msgs
    tf
    cv_bridge
    livox_ros_driver
)

find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")

set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${catkin_DEVEL_PREFIX}/include
  ${EIGEN3_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${livox_ros_driver_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/src
  ${PROJECT_SOURCE_DIR}/src/loam/include
  ${PROJECT_SOURCE_DIR}/src/tools
  ${PROJECT_SOURCE_DIR}/src/rgb_map
  ${PROJECT_SOURCE_DIR}/src/meshing
)

catkin_package()

# =================================================================================
# MODIFICATION 1: Create a static library for code shared between targets
# =================================================================================
add_library(r3live_lib STATIC
    src/loam/include/kd_tree/ikd_Tree.cpp
    src/loam/include/FOV_Checker/FOV_Checker.cpp
    src/loam/IMU_Processing.cpp
)
# We must also set the include directories for this new library
target_include_directories(r3live_lib PUBLIC ${PROJECT_SOURCE_DIR}/src/loam/include)
set_target_properties(r3live_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(r3live_LiDAR_front_end src/loam/LiDAR_front_end.cpp)
add_dependencies(r3live_LiDAR_front_end ${catkin_EXPORTED_TARGETS} livox_ros_driver_generate_messages_cpp)
target_link_libraries(r3live_LiDAR_front_end ${catkin_LIBRARIES} ${PCL_LIBRARIES})

add_executable(test_timer src/tools/test_timer.cpp)
target_link_libraries(test_timer ${catkin_LIBRARIES})

add_executable(r3live_mapping
    src/r3live.cpp
    src/r3live_lio.cpp
    # REMOVED shared source files from here
    src/rgb_map/offline_map_recorder.cpp
    src/r3live_vio.cpp
    src/optical_flow/lkpyramid.cpp
    src/rgb_map/rgbmap_tracker.cpp
    src/rgb_map/image_frame.cpp
    src/rgb_map/pointcloud_rgbd.cpp
)

add_dependencies(r3live_mapping ${catkin_EXPORTED_TARGETS} livox_ros_driver_generate_messages_cpp)
target_link_libraries(r3live_mapping
    r3live_lib # MODIFICATION 2: Link the shared library instead of compiling its sources
    ${catkin_LIBRARIES}
    ${Boost_LIBRARIES}
    Boost::filesystem
    Boost::serialization
    ${OpenCV_LIBRARIES}
    pcl_common
    pcl_io
)

find_package(CGAL QUIET)
if(CGAL_FOUND)
    # ... (CGAL part remains unchanged) ...
endif()

if(BUILD_PYTHON_BINDINGS)
    find_package(pybind11 CONFIG REQUIRED)
    find_package(Python3 REQUIRED COMPONENTS Interpreter Development)

    pybind11_add_module(r3live_core MODULE
        bindings/r3live_core_bindings.cpp
        # Assuming these files contain the API implementation and are not shared elsewhere
        # If types.cpp, etc. are needed by other targets, they should also go in r3live_lib
        src/python_api/types.cpp
        src/python_api/lio_api.cpp
        src/python_api/vio_api.cpp
        src/python_api/photometric_api.cpp
        src/python_api/imu_api.cpp
        src/python_api/kdtree_api.cpp
        src/python_api/global_map_api.cpp
        src/rgb_map/pointcloud_rgbd.cpp
        src/rgb_map/image_frame.cpp
        # REMOVED shared source files from here
    )

    if(DEFINED CATKIN_PACKAGE_PYTHON_DESTINATION)
        set(R3LIVE_PYTHON_RELATIVE_DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION})
    else()
        set(R3LIVE_PYTHON_RELATIVE_DESTINATION
            lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/dist-packages)
    endif()

    get_filename_component(R3LIVE_PYTHON_RELATIVE_PARENT
        ${R3LIVE_PYTHON_RELATIVE_DESTINATION} DIRECTORY)

    if(R3LIVE_PYTHON_RELATIVE_PARENT STREQUAL "")
        set(R3LIVE_PYTHON_RELATIVE_PARENT ${R3LIVE_PYTHON_RELATIVE_DESTINATION})
    endif()

    set(R3LIVE_PYTHON_OUTPUT_DIR
        ${CATKIN_DEVEL_PREFIX}/${R3LIVE_PYTHON_RELATIVE_PARENT})
    file(MAKE_DIRECTORY ${R3LIVE_PYTHON_OUTPUT_DIR})

    message(STATUS "r3live_core Python module output -> ${R3LIVE_PYTHON_OUTPUT_DIR}")

    set_target_properties(r3live_core PROPERTIES
        PREFIX ""
        OUTPUT_NAME "r3live_core"
        LIBRARY_OUTPUT_DIRECTORY ${R3LIVE_PYTHON_OUTPUT_DIR}
    )

    set(R3LIVE_PYTHON_PACKAGE_DIR
        ${CATKIN_DEVEL_PREFIX}/${R3LIVE_PYTHON_RELATIVE_DESTINATION})
    if(NOT R3LIVE_PYTHON_PACKAGE_DIR STREQUAL ${R3LIVE_PYTHON_OUTPUT_DIR})
        file(MAKE_DIRECTORY ${R3LIVE_PYTHON_PACKAGE_DIR})
    endif()

    set(R3LIVE_CORE_POST_BUILD_CMDS
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:r3live_core>
            ${R3LIVE_PYTHON_OUTPUT_DIR}/)

    if(NOT R3LIVE_PYTHON_PACKAGE_DIR STREQUAL ${R3LIVE_PYTHON_OUTPUT_DIR})
        list(APPEND R3LIVE_CORE_POST_BUILD_CMDS
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_FILE:r3live_core>
                ${R3LIVE_PYTHON_PACKAGE_DIR}/)
    endif()

    # Keep Python orchestration repo in sync with freshly built binding (plan §6)
    set(R3LIVE_PY_SOURCE_REPO ${PROJECT_SOURCE_DIR}/../r3live-master-python)
    set(R3LIVE_PY_COPY_DIR ${R3LIVE_PY_SOURCE_REPO}/r3live_py)
    if(EXISTS ${R3LIVE_PY_SOURCE_REPO})
        file(MAKE_DIRECTORY ${R3LIVE_PY_COPY_DIR})
        list(APPEND R3LIVE_CORE_POST_BUILD_CMDS
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_FILE:r3live_core>
                ${R3LIVE_PY_COPY_DIR}/)
    else()
        message(WARNING "r3live_master_python repository not found; skip copying r3live_core to Python package directory")
    endif()

    add_custom_command(TARGET r3live_core POST_BUILD
        ${R3LIVE_CORE_POST_BUILD_CMDS}
    )

    target_include_directories(r3live_core PRIVATE
        src
        src/python_api
        src/loam
        src/loam/include
        src/rgb_map
        src/tools
        ${EIGEN3_INCLUDE_DIR}
        ${EIGEN3_INCLUDE_DIRS}
        ${PCL_INCLUDE_DIRS}
        ${catkin_INCLUDE_DIRS}
        ${Boost_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
    )

    target_link_libraries(r3live_core PRIVATE
        r3live_lib # MODIFICATION 3: Link the shared library here as well
        pybind11::module
        ${Boost_LIBRARIES}
        Boost::serialization
        ${OpenCV_LIBRARIES}
        ${PCL_LIBRARIES}
        ${catkin_LIBRARIES}
        Python3::Python
    )

    if(OpenMP_CXX_FOUND)
        target_link_libraries(r3live_core PRIVATE OpenMP::OpenMP_CXX)
    endif()

    install(TARGETS r3live_core
        LIBRARY DESTINATION ${R3LIVE_PYTHON_RELATIVE_PARENT}
    )
endif()

install(TARGETS
    r3live_LiDAR_front_end
    test_timer
    r3live_mapping
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

if(TARGET r3live_meshing)
    install(TARGETS r3live_meshing
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
    )
endif()
