# SPDX-FileCopyrightText: Copyright (c) 2021 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.18)
project(p450_pointpillars LANGUAGES CXX CUDA)
find_package(CUDAToolkit REQUIRED)
find_library(TENSORRT_LIB nvinfer REQUIRED)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_ARCHITECTURES 87)

file(GLOB CORE_SOURCES CONFIGURE_DEPENDS
    src/pointpillar/*.cu src/pointpillar/*.cpp)
add_library(pointpillar_core SHARED
    ${CORE_SOURCES} src/common/tensor.cu src/common/tensorrt.cpp)
target_include_directories(pointpillar_core PUBLIC src src/pointpillar)
target_link_libraries(pointpillar_core PUBLIC CUDA::cudart ${TENSORRT_LIB})
target_compile_options(pointpillar_core PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr>)

add_library(p450_pillar SHARED p450_pillar.cpp)
target_link_libraries(p450_pillar PRIVATE pointpillar_core)
set_target_properties(p450_pillar PROPERTIES BUILD_RPATH "$ORIGIN")
