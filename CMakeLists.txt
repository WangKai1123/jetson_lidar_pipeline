cmake_minimum_required(VERSION 3.18)
project(JetsonLidarPipeline LANGUAGES C++ CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CUDA_STANDARD 17)





set(CMAKE_CUDA_ARCHITECTURES 72 87)

include_directories(include)


file(GLOB_BECURSE SOURCES

    "src/core/*.cu"
    "src/driver/*.cpp" 
    "src/algo/*.cu"
    "src/main.cpp"

)

# 编译可执行文件
add_executable(lidar_cpp ${SOURCES})

# 链接CUDA 库
target_link_libraries(lidar_app PRIVATE cuda cudart)
