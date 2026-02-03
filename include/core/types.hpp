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

// 将一整块内存在“统一内存”中分配的一帧点云
struct PointCloudFrame {
    std::uint64_t timestamp;
    std::uint32_t point_count;

    // 在工程中，可以使用指针指向另一块预分配的大内存；
    // 这里为了简单直接放在结构体中。
    PointXYZI points[lidar_config::MAX_POINTS_PER_FRAME];
};
