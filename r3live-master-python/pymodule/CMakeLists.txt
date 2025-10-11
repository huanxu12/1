cmake_minimum_required(VERSION 3.18)
project(r3live_core_stub LANGUAGES CXX)
find_package(pybind11 REQUIRED)
pybind11_add_module(r3live_core MODULE ../src/r3live_core_bindings.cpp)
set_target_properties(r3live_core PROPERTIES OUTPUT_NAME "r3live_core" PREFIX "")

