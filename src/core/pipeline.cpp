/**
 * 激光雷达流水线实现文件
 *
 * 此文件包含 LidarPipeline 类的实现，负责管理整个激光雷达数据处理流水线。
 * 主要功能包括流水线的启动、停止、运行控制以及算法线程循环。
 *
 * 核心设计：
 * 1. 多线程架构：驱动线程（生产者）和算法线程（消费者）分离
 * 2. 环形缓冲区：作为线程间的数据交换通道，避免锁竞争
 * 3. 零拷贝内存：CPU 和 GPU 共享内存，减少数据传输开销
 * 4. 原子操作：使用内存序保证线程间同步的正确性和性能
 */

#include "../../include/core/pipeline.hpp"

#include <iostream>

LidarPipeline::LidarPipeline()
    // 在这里调用构造函数初始化分配内存，调用的是FramePool<4> 的默认构造函数
    : frame_pool_(),
      stats_(),
      lidar_driver_(&frame_pool_, &stats_) {}

LidarPipeline::~LidarPipeline() {
    stop();
}

bool LidarPipeline::start(const std::string& device_ip, int port) {
    // 检查流水线是否已经在运行
    // 使用 memory_order_acquire 保证在读取 running_ 标志时，
    // 能观察到之前所有对此标志的写入操作（包括其他线程的修改）
    if (running_.load(std::memory_order_acquire)) {
        return true;
    }

    // 初始化激光雷达驱动
    // 当前为模拟模式，真实场景下这里会调用厂商 SDK 初始化硬件
    if (!lidar_driver_.init(device_ip, port)) {
        std::cerr << "[Pipeline] Failed to init lidar driver." << std::endl;
        return false;
    }

    // 设置运行标志为 true
    // 使用 memory_order_release 保证此写入操作对所有使用 memory_order_acquire
    // 读取此标志的线程可见，建立同步关系
    running_.store(true, std::memory_order_release);

    // 启动驱动线程（生产者）
    // 驱动线程负责从激光雷达读取数据并写入环形缓冲区
    lidar_driver_.start();

    // 启动算法线程（消费者）
    // 算法线程负责从环形缓冲区读取数据并进行 GPU 加速处理
    algo_thread_ = std::thread(&LidarPipeline::algo_loop, this);

    std::cout << "[Pipeline] Started." << std::endl;
    return true;
}

void LidarPipeline::stop() {
    if (!running_.load(std::memory_order_acquire)) {
        return;
    }

    running_.store(false, std::memory_order_release);

    // 先停驱动，避免继续往池里写新数据
    lidar_driver_.stop();

    if (algo_thread_.joinable()) {
        algo_thread_.join();
    }

    std::cout << "[Pipeline] Stopped." << std::endl;
}

void LidarPipeline::run_for(std::chrono::seconds duration) {
    if (!start("192.168.1.201", 2368)) {
        return;
    }

    std::this_thread::sleep_for(duration);
    stop();

    // 简单打印一次统计信息：方便在 Jetson 上快速评估负载
    const auto& s = stats();
    std::cout << "[Pipeline][Stats] produced="  << s.produced_frames.load()
              << " processed=" << s.processed_frames.load()
              << " dropped="   << s.dropped_frames.load()
              << std::endl;
}

void LidarPipeline::algo_loop() {
    while (running_.load(std::memory_order_acquire)) {
        auto slot = frame_pool_.consume();
        if (!slot) {   
            // 当前没有可处理的数据，稍作休眠
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }

        // DEBUG: 打印消费的 slot 信息
        std::cout << "[Algo  ] Consumed slot #" << slot->id 
                  << ", frame timestamp=" << slot->host_ptr->lidar_frame.timestamp
                  << ", points=" << slot->host_ptr->lidar_frame.point_count << std::endl;

        // 这里仅调用算法接口，内部可以自由演进
        run_detection(&slot->host_ptr->lidar_frame);
        
        std::cout << "[Algo  ] Processed slot #" << slot->id << std::endl;

        frame_pool_.release(slot);
        std::cout << "[Algo  ] Released slot #" << slot->id 
                  << " back to free queue" << std::endl;

        stats_.processed_frames.fetch_add(1, std::memory_order_relaxed);
    }
}

