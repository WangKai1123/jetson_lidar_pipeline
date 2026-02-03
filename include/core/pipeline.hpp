#pragma once

#include <atomic>
#include <thread>
#include <chrono>

#include "ring_buffer.hpp"
#include "config.hpp"
#include "stats.hpp"
#include "../driver/lidar_driver.hpp"
#include "../algo/detector.hpp"

/**
 * LidarPipeline
 *
 * - 统一管理：零拷贝帧池、LiDAR 驱动线程、算法线程
 * - 提供简单的 start/stop 接口，便于上层集成到服务/进程管理框架
 * - 算法只暴露 run_detection 接口，后续可在 algo 模块内部自由优化
 */
class LidarPipeline {
public:
    using FramePoolT = LidarFramePool;

    LidarPipeline();
    ~LidarPipeline();

    // 初始化并启动整个管线
    bool start(const std::string& device_ip, int port);

    // 停止所有线程并回收资源
    void stop();

    // 简单运行一段时间（用于 demo / 测试），随后自动 stop
    void run_for(std::chrono::seconds duration);

    // 只读访问当前统计数据（便于上层打印/监控）
    const lidar_stats::PipelineStats& stats() const { return stats_; }

private:
    void algo_loop();

    FramePoolT                 frame_pool_;
    lidar_stats::PipelineStats stats_;
    LidarDriver                lidar_driver_;

    std::atomic<bool>          running_{false};
    std::thread                algo_thread_;
};

