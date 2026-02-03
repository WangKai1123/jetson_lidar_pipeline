cmake_minimum_required(VERSION 3.18)
project(JetsonLidarPipeline LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CUDA_STANDARD 17)





set(CMAKE_CUDA_ARCHITECTURES 72 87)

include_directories(${CMAKE_SOURCE_DIR}/include)

# 收集源码（注意 GLOB_RECURSE 拼写）
file(GLOB_RECURSE SOURCES
    "${CMAKE_SOURCE_DIR}/src/core/*.cpp"
    "${CMAKE_SOURCE_DIR}/src/core/*.cu"
    "${CMAKE_SOURCE_DIR}/src/driver/*.cpp"
    "${CMAKE_SOURCE_DIR}/src/algo/*.cu"
    "${CMAKE_SOURCE_DIR}/src/main.cpp"
)

# 编译可执行文件
add_executable(lidar_app ${SOURCES})

set_target_properties(lidar_app PROPERTIES
    CUDA_SEPARABLE_COMPILATION ON
)

# 链接 CUDA 运行库
target_link_libraries(lidar_app PRIVATE cuda cudart)
