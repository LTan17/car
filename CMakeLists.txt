cmake_minimum_required(VERSION 3.10.0)

project(UCR2026 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED)
find_package(CUDA REQUIRED)

include_directories(/usr/local/cuda-10.2/targets/aarch64-linux/include)

link_directories(/usr/local/cuda-10.2/targets/aarch64-linux/lib)
link_directories(/usr/lib/aarch64-linux-gnu)

add_subdirectory(src)

add_executable(main ./main.cpp)


target_include_directories(main PRIVATE ./include)

target_link_libraries(main PRIVATE
    app_core
    Threads::Threads
    cudart
    stdc++fs
    nvinfer
    nvinfer_plugin
)

