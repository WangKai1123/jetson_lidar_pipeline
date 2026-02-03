#include "../../include/core/pipeline.hpp"

#include <iostream>

LidarPipeline::LidarPipeline()
    : frame_pool_(),
      stats_(),
      lidar_driver_(&frame_pool_, &stats_) {}

LidarPipeline::~LidarPipeline() {
    stop();
}

bool LidarPipeline::start(const std::string& device_ip, int port) {
    if (running_.load(std::memory_order_acquire)) {
        return true;
    }

    if (!lidar_driver_.init(device_ip, port)) {
        std::cerr << "[Pipeline] Failed to init lidar driver." << std::endl;
        return false;
    }

    running_.store(true, std::memory_order_release);

    // 启动驱动线程
    lidar_driver_.start();

    // 启动算法线程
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
                  << ", frame timestamp=" << slot->host_ptr->timestamp
                  << ", points=" << slot->host_ptr->point_count << std::endl;

        // 这里仅调用算法接口，内部可以自由演进
        run_detection(slot->dev_ptr);
        
        std::cout << "[Algo  ] Processed slot #" << slot->id << std::endl;

        frame_pool_.release(slot);
        std::cout << "[Algo  ] Released slot #" << slot->id 
                  << " back to free queue" << std::endl;

        stats_.processed_frames.fetch_add(1, std::memory_order_relaxed);
    }
}

