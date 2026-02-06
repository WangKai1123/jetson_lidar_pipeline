#include "../../include/driver/lidar_driver.hpp"
#include <iostream>
#include <chrono>
#include <cstring> // for memcpy
#include <cmath>   // for sin/cos simulation

using namespace std::chrono_literals;

LidarDriver::LidarDriver(LidarFramePool* pool,
                         lidar_stats::PipelineStats* stats)
    : pool_(pool), stats_(stats), running_(false) {}

LidarDriver::~LidarDriver() {
    stop();
}

bool LidarDriver::init(const std::string& device_ip, int port) {
    // 这里原本可以调用真实厂商 SDK 的初始化代码
    // 当前工程默认工作在“模拟模式”，只打印配置参数，方便无雷达环境开发调试。
    std::cout << "[Driver] (Simulated) Initialized LiDAR at "
              << device_ip << ":" << port << std::endl;
    return true;
}

void LidarDriver::start() {
    if (running_) return;
    running_ = true;

    // 启动线程，绑定到 driver_loop 函数
    driver_thread_ = std::thread(&LidarDriver::driver_loop, this);
    std::cout << "[Driver] Thread started." << std::endl;
}

void LidarDriver::stop() {
    if (!running_) return;
    running_ = false;
    if (driver_thread_.joinable()) {
        driver_thread_.join();
    }
    std::cout << "[Driver] Thread stopped." << std::endl;
}

// 独立封装一个“模拟数据填充”接口，后续可在此处替换为真实雷达数据拷贝
static void fill_simulated_pointcloud(PointCloudFrame* frame,
                                      std::uint64_t frame_index) {
    frame->timestamp   = frame_index;

    // 简单生成一圈正弦波点云作为示例
    const int simulate_points = 1000;
    frame->point_count = simulate_points;

    for (int i = 0; i < simulate_points; ++i) {
        float angle = static_cast<float>(i) * 0.01f;
        frame->points[i].x = std::cos(angle);
        frame->points[i].y = std::sin(angle);
        frame->points[i].z = 0.0f;
        frame->points[i].intensity = 1.0f;
    }
}

// 当前实现：模拟一个简单的 LiDAR 数据流，周期性地填充点云帧
// 未来若接入真实雷达，只需把 fill_simulated_pointcloud 替换为 SDK 读包 + 解析逻辑
void LidarDriver::driver_loop() {
    std::uint64_t frame_count = 0;
    while (running_) {
        auto slot = pool_->acquire_free();
        if (!slot) {
            std::cerr << "[Driver] Pool exhausted, dropping frame!" << std::endl;
            if (stats_) {
                stats_->dropped_frames.fetch_add(1, std::memory_order_relaxed);
            }
            std::this_thread::sleep_for(1ms);
            continue;
        }

        // DEBUG: 打印获取的 slot 信息
        std::cout << "[Driver] Acquired slot #" << slot->id 
                  << " for frame " << frame_count << std::endl;

        // 使用模拟函数填充一帧点云（CPU 写入到零拷贝内存）
        //fill_simulated_pointcloud(slot->host_ptr, frame_count);
         fill_simulated_pointcloud(slot->lidar_host_ptr, frame_count);
        
        // DEBUG: 打印填充完成信息
        std::cout << "[Driver] Filled slot #" << slot->id 
                  << " with " << slot->lidar_host_ptr->point_count << " points, "
                  << "timestamp=" << slot->lidar_host_ptr->timestamp << std::endl;

        // 发布到就绪队列，供算法线程消费
        pool_->produce(slot);
        std::cout << "[Driver] Produced slot #" << slot->id 
                  << " to ready queue" << std::endl;
        
        if (stats_) {
            stats_->produced_frames.fetch_add(1, std::memory_order_relaxed);
        }

        frame_count++;

        // 模拟 10 Hz 采样频率
        std::this_thread::sleep_for(100ms);
    }
}

