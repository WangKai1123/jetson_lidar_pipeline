#pragma once

#include <atomic>
#include <cstddef>

#include "types.hpp"

// 外部的 Jetson 内存分配/释放函数（在 memory_manager.cu 中实现）
void* allocate_jetson_memory(std::size_t size);
void* get_device_pointer(void* host_ptr);
void  free_jetson_memory(void* host_ptr);

// usage: FramePool<4> g_pool;
template <std::size_t PoolSize>
class FramePool {
public:
    struct Slot {
        PointCloudFrame* host_ptr;  // CPU 写入
        PointCloudFrame* dev_ptr;   // GPU 读取
        int id;
    };

    FramePool()
        : free_head_(0),
          free_tail_(PoolSize),
          ready_head_(0),
          ready_tail_(0) {
        // 预分配所有帧内存，分配4帧的零拷贝内存
        for (std::size_t i = 0; i < PoolSize; ++i) {
            void* raw = allocate_jetson_memory(sizeof(PointCloudFrame));
            slots_[i].host_ptr = static_cast<PointCloudFrame*>(raw);
            slots_[i].dev_ptr = static_cast<PointCloudFrame*>(get_device_pointer(raw));
            slots_[i].id = static_cast<int>(i);

            // 初始化空闲队列
            free_indices_[i] = static_cast<int>(i);
        }
    }

    ~FramePool() {
        // 释放所有分配的 pinned / zero-copy 内存
        for (std::size_t i = 0; i < PoolSize; ++i) {
            if (slots_[i].host_ptr) {
                free_jetson_memory(slots_[i].host_ptr);
                slots_[i].host_ptr = nullptr;
                slots_[i].dev_ptr = nullptr;
            }
        }
    }

    // ===============================
    // 生产者（Driver）接口
    // ===============================

    // 获取一个可以写的 Slot；如果池子暂时用光，返回 nullptr
    Slot* acquire_free() {
        std::size_t h = free_head_.load(std::memory_order_relaxed);
        if (h == free_tail_.load(std::memory_order_acquire)) {
            // 队列空
            return nullptr;
        }

        int idx = free_indices_[h % (PoolSize * 2)];
        free_head_.store(h + 1, std::memory_order_release);
        return &slots_[idx];
    }

    // 将写满的数据发布到“就绪队列”
    void produce(Slot* s) {
        std::size_t t = ready_tail_.load(std::memory_order_relaxed);
        ready_indices_[t % (PoolSize * 2)] = s->id;
        ready_tail_.store(t + 1, std::memory_order_release);
    }

    // ===============================
    // 消费者（Algo）接口
    // ===============================

    // 获取一个待处理的 Slot；如果当前没有新数据，返回 nullptr
    Slot* consume() {
        std::size_t h = ready_head_.load(std::memory_order_relaxed);
        if (h == ready_tail_.load(std::memory_order_acquire)) {
            // 队列空
            return nullptr;
        }

        int idx = ready_indices_[h % (PoolSize * 2)];
        ready_head_.store(h + 1, std::memory_order_release);
        return &slots_[idx];
    }

    // 处理完成后，把 Slot 归还到空闲队列
    void release(Slot* s) {
        std::size_t t = free_tail_.load(std::memory_order_relaxed);
        free_indices_[t % (PoolSize * 2)] = s->id;
        free_tail_.store(t + 1, std::memory_order_release);
    }

private:
    Slot slots_[PoolSize];

    // 空闲队列：存放“可写入”的 Slot ID
    int free_indices_[PoolSize * 2];   // 简单加倍，避免环绕边界问题
    // 就绪队列：存放“待算法处理”的 Slot ID
    int ready_indices_[PoolSize * 2];

    std::atomic<std::size_t> free_head_;
    std::atomic<std::size_t> free_tail_;
    std::atomic<std::size_t> ready_head_;
    std::atomic<std::size_t> ready_tail_;
};

