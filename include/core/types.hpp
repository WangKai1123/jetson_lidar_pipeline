#pragma once

#include <cstdint>
#include <cstddef>

#include "config.hpp"

struct PointXYZI {
    float x;
    float y;
    float z;
    float intensity;
};

// 将一整块内存在"统一内存"中分配的一帧点云
struct PointCloudFrame {
    std::uint64_t timestamp;
    
    std::uint32_t point_count;
    
    // 性能分析时间戳（微秒级，用于计算端到端延迟）
    std::uint64_t acquire_time_us;   // Driver 获取 slot 的时间
    std::uint64_t produce_time_us;   // Driver 发布到队列的时间
    std::uint64_t consume_time_us;   // Algo 从队列取出的时间
    std::uint64_t release_time_us;   // Algo 处理完归还的时间

    // 在工程中，可以使用指针指向另一块预分配的大内存；
    // 这里为了简单直接放在结构体中。
    PointXYZI points[lidar_config::MAX_POINTS_PER_FRAME];
};
