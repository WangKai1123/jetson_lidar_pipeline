#pragma once

#include <atomic>
#include <cstdint>

// 轻量级的流水线统计信息结构，主要关注帧级别的吞吐和丢帧情况。
namespace lidar_stats {

struct PipelineStats {
    std::atomic<std::uint64_t> produced_frames{0};   // Driver 成功写入池中的帧数
    std::atomic<std::uint64_t> dropped_frames{0};    // 因池满而丢弃的帧数
    std::atomic<std::uint64_t> processed_frames{0};  // Algo 成功处理完成的帧数
};

}  // namespace lidar_stats

