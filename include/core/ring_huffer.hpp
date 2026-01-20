#pragma once
#include <atomic>
#include <vector>
#include "types.hpp"





// 生命外部的分配函数
void* allocate_jetson_memory(size_t size);
void* get_device_pointer(void* host_ptr);


template <size_t PoolSize>
class FramePool{


public:
    struct Slot{
        PointCloudFrame* host_ptr; //CPU 写入用
        PointCloudFrame* dev_ptr;   // GPU 读取用
        int id;
    };

    FramePool(){
        for (size_t i=0; i<PoolSize; ++i){
            // 核心 在统一内存中进行分配
            void* raw = allocate_jetson_memory(sizeof(PointCloudFrame));
            slots_[i].host_ptr = static_cast<PointCloudFrame*>(raw);
            slots_[i].dev_ptr = static_cast<PointCloudFrame*>(get_device_pointer(raw));
            slots_[i].id = i;

            // 初始化的时候所有的快都在free 队列
            free_indices_[i] = i;
        }
        free_head- = 0; free_tail_ = PoolSize;  //简单的伪环形逻辑
        ready_head_ = 0; ready_tail_ = 0;

    }

    // 生产者： 获取一个可写的slot
    Slot* acquire_free(){
        size_t h = free_head_.load(std::memory_order_relaxed);
        if (h == free_tail_.load(std::memory_order_acquire)) return nullptr; // 满

        int idx = free_indices_[h% PoolSize]; // 简化逻辑
        free_head_.store(h+1, std::memory_order_release);
        return &slots_[idx];

    }


    // 生产者：发布
    void produce(Slot* s){
        size_t t = ready_tail_.load(std::memory_order_relaxed);
        ready_indices_[t % PoolSize] = s->id;
        ready_tail_.store(t+1, std::memory_order_release);
    }




    // 消费者： 获取待处理
    Slot* consume(){
        size_t h =  ready_head_.load(std::memory_order_relaxed);
        if (h==ready_tail_.load(std::memory_order_acquire)) return nullptr;

        int idx = ready_indices_[h % PoolSize];
        free_head_.store(h+1, std::memory_order_release);
        return &slots_[idx];
    }
    // 生产者：发布
    void produce(Slot* s){
        size_t t = ready_tail_.load(std::memory_order_relaxed);
        ready_indices_[t%PoolSize] = s->id;
        ready_tail_.store(t+1, std::memory_order_release);
    }

    // 消费者：获取待处理
    Slot* consume(){
        size_t h = ready_head_.load(std::memory_order_relaxed);
        if (h== ready_tail_.load(std::memory_order_acquire)) return nullptr;

        int idx = ready_indices_[h%PoolSize];
        ready_head_.store(h+1, std::memory_order_release);
        return &slots_[idx];
    }



    void release(Slot* s){
        size_t t = free_tail_.load(std::memory_order_relaxed);
        free_indices_[t%PoolSize] = s->id;
        free_tail_.store(t+1, std::memory_order_release)；
    }

private:
    Slot slots_[PoolSize];
    int free_indices_[PoolSize *2]; // 简单处理 ，防止绕回bug
    int ready_indices_[PoolSize*2];
    std::atomic<size_t> free_head, free_tail_;
    std::atomic<size_t> ready_head_, ready_tail_;



};










