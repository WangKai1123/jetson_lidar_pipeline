#pragma once

#include <cstddef>

// 所有与内存大小/池大小相关的“硬件相关参数”集中放在这里，
// 方便针对不同 Jetson 机型或不同雷达配置做编译期调整。
namespace lidar_config {

// 单帧允许的最大点数：根据实际雷达规格 + 安全余量设置
constexpr std::size_t MAX_POINTS_PER_FRAME = 200000;

// 环形缓冲池大小：决定最多缓存多少帧点云
// 嵌入式上通常 2~4 就够用，过大只会占内存。
constexpr std::size_t FRAME_POOL_SIZE = 4;

}  // namespace lidar_config

