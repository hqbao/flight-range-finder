# Author: Bao HQ. Copyright (c) Bao HQ, all rights reserved. Use requires a paid license, see LICENSE.
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/libs/vl53l1x" "${CMAKE_CURRENT_LIST_DIR}/main")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(xiao_lidar)
