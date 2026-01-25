#pragma once
#include <cstdint>

constexpr size_t MAX_POINTS_PER_FRAME = 200000;

struct PointXYZI{
    float x, y, z;
    float intensity;
};



// 将一整块内存在 “统一内存” 中分配

struct PointCloudFrame{
    uint64_t timestamp;
    uint32_t point_count;


    // 在工程中，可以使用指针指向另一块预分配的大内存
    PointXYZI points[MAX_POINTS_PER_FRAME];
};



