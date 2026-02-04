/**
 * 高性能 LiDAR HPC 框架入口
 *
 * - 使用 LidarPipeline 统一管理零拷贝帧池、驱动线程、算法线程
 * - main 只负责配置与启动，便于以后嵌入到更大的系统中
 */

#include <iostream>
#include <chrono>

#include "core/pipeline.hpp"

int main() {
    std::cout << "Starting Jetson Lidar Pipeline..." << std::endl;





    // 这个代码是入口代码，在这里的时候调用pipeline 这个类的构造函数
    LidarPipeline pipeline;
    // Demo：简单运行 3 秒后退出；工程中可改为 run() + 信号控制
    pipeline.run_for(std::chrono::seconds(3));

    std::cout << "Pipeline stopped." << std::endl;
    return 0;
}
