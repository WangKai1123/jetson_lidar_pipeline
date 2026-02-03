#pragma once
#include <atomic>
#include <vector>
#include "types.hpp"





// 生命外部的分配函数
void* allocate_jetson_memory(size_t size);
void* get_device_pointer(void* host_ptr);

// 里面的东西是size_t PoolSize 表示我们要传递的东西是一个整数
// template <typename T> 表示我们要传递的东西是一个数据类型  比如说 int / float/ myclass
// usage:    FramePool<100> imu_pools;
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


    // ==========================================
    // 生产者 (Driver) 调用的函数
    // ==========================================

    // 生产者： 获取一个可写的slot
    // 生产者一直获取空闲内存块
    Slot* acquire_free(){
        // 看一眼头在哪
        size_t h = free_head_.load(std::memory_order_relaxed);
        // 看一眼尾巴在哪
        if (h == free_tail_.load(std::memory_order_acquire)) return nullptr; // 满

        // 取出对应的ID
        int idx = free_indices_[h% PoolSize]; // 简化逻辑
        // 头往前挪一步
        free_head_.store(h+1, std::memory_order_release);
        return &slots_[idx];

    }


    // 生产者：发布
    void produce(Slot* s){
        size_t t = ready_tail_.load(std::memory_order_relaxed);
        ready_indices_[t % PoolSize] = s->id;
        ready_tail_.store(t+1, std::memory_order_release);
    }


    // ==========================================
    // 消费者 (Algo) 调用的函数
    // ==========================================

    // 消费者： 获取待处理
    Slot* consume(){
        // ready_head 是那个原子变量，用来记录消费者当前处理到了队列中的哪个位置
        // load 是原子变量的专门的读取方法， 不能直接使用 h = ready_head_  必须显式调用load()
        size_t h =  ready_head_.load(std::memory_order_relaxed);
        if (h==ready_tail_.load(std::memory_order_acquire)) return nullptr;

        int idx = ready_indices_[h % PoolSize];
        
        // 把 free_head_ 的值加一
        free_head_.store(h+1, std::memory_order_release);
        return &slots_[idx];
    }



    void release(Slot* s){
        size_t t = free_tail_.load(std::memory_order_relaxed);
        free_indices_[t%PoolSize] = s->id;
        free_tail_.store(t+1, std::memory_order_release)；
    }

private:
    Slot slots_[PoolSize];
    
    // 空闲队列，存放空的，没人用的内存块ID  
    // 初始状态 [0,1,2,3]
    int free_indices_[PoolSize *2]; // 简单处理 ，防止绕回bug

    // 就绪队列 写满了数据，等待算法处理的内存块ID 
    int ready_indices_[PoolSize*2];

    // 原子操作，为啥用原子操作，因为原子操作快点，用锁的开销比较大
    std::atomic<size_t> free_head, free_tail_;
    std::atomic<size_t> ready_head_, ready_tail_;



};










