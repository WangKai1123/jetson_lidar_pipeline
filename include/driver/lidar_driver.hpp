#pragma once

#include <atomic>
#include <thread>
#include <string>

#include "../core/ring_buffer.hpp"
#include "../core/stats.hpp"
#include "../core/multi_modal_ring_buffer.hpp"
// 前置声明，避免循环依赖。
// 使用配置中的 FRAME_POOL_SIZE 作为环形缓冲池大小。
using LidarFramePool = MultiModalFramePool<lidar_config::FRAME_POOL_SIZE>;

class LidarDriver {
public:
    // 构造函数：必须传入全局唯一的内存池指针；
    // 可选传入统计指针，用于记录生产/丢弃帧数（不拥有）。
    explicit LidarDriver(LidarFramePool* pool,
                         lidar_stats::PipelineStats* stats = nullptr);
    ~LidarDriver();

    // 初始化设备（真实工程中这里会调用厂商 SDK）
    bool init(const std::string& device_ip, int port);

    // 启动采集线程
    void start();

    // 停止采集线程
    void stop();

private:
    // 采集主循环：从 LiDAR 读取数据，写入零拷贝内存
    void driver_loop();

    LidarFramePool*               pool_;   // 不拥有，只是引用全局池
    lidar_stats::PipelineStats*   stats_;  // 不拥有，统计信息指针（可空）
    std::atomic<bool>             running_;   // 线程运行标志
    std::thread                   driver_thread_;
};
