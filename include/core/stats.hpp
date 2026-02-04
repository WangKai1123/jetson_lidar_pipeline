#pragma once

#include <atomic>
#include <cstdint>
#include <algorithm>
#include <limits>
#include <chrono>

// 轻量级的流水线统计信息结构，主要关注帧级别的吞吐和丢帧情况。
namespace lidar_stats {

struct PipelineStats {
    // 基本计数
    std::atomic<std::uint64_t> produced_frames{0};   // Driver 成功写入池中的帧数
    std::atomic<std::uint64_t> dropped_frames{0};    // 因池满而丢弃的帧数
    std::atomic<std::uint64_t> processed_frames{0};  // Algo 成功处理完成的帧数
    
    // 延迟统计（微秒级）
    std::atomic<std::uint64_t> total_e2e_latency_us{0};     // 端到端总延迟（用于计算平均）
    std::atomic<std::uint64_t> min_e2e_latency_us{UINT64_MAX}; // 最小端到端延迟
    std::atomic<std::uint64_t> max_e2e_latency_us{0};       // 最大端到端延迟
    
    std::atomic<std::uint64_t> total_kernel_time_us{0};     // GPU kernel 总耗时
    std::atomic<std::uint64_t> min_kernel_time_us{UINT64_MAX};
    std::atomic<std::uint64_t> max_kernel_time_us{0};
    
    // 用于计算 FPS 的临时计数器（每秒重置）
    std::atomic<std::uint64_t> last_produced_count{0};  // 上一秒的生产帧数    
    std::atomic<std::uint64_t> last_processed_count{0}; // 上一秒的处理帧数  
    
    // 更新延迟统计（线程安全的 min/max 更新）
    void update_e2e_latency(std::uint64_t latency_us) {
        total_e2e_latency_us.fetch_add(latency_us, std::memory_order_relaxed);
        
        // 更新最小值
        std::uint64_t old_min = min_e2e_latency_us.load(std::memory_order_relaxed);
        while (latency_us < old_min && 
               !min_e2e_latency_us.compare_exchange_weak(old_min, latency_us, 
                                                         std::memory_order_relaxed));
        
        // 更新最大值
        std::uint64_t old_max = max_e2e_latency_us.load(std::memory_order_relaxed);
        while (latency_us > old_max && 
               !max_e2e_latency_us.compare_exchange_weak(old_max, latency_us, 
                                                         std::memory_order_relaxed));
    }
    
    void update_kernel_time(std::uint64_t time_us) {
        total_kernel_time_us.fetch_add(time_us, std::memory_order_relaxed);
        
        std::uint64_t old_min = min_kernel_time_us.load(std::memory_order_relaxed);
        while (time_us < old_min && 
               !min_kernel_time_us.compare_exchange_weak(old_min, time_us, 
                                                         std::memory_order_relaxed));
        
        std::uint64_t old_max = max_kernel_time_us.load(std::memory_order_relaxed);
        while (time_us > old_max && 
               !max_kernel_time_us.compare_exchange_weak(old_max, time_us, 
                                                         std::memory_order_relaxed));
    }
};

}  // namespace lidar_stats
