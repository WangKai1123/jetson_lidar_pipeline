#pragma once
#include <atomic>
#include <vector>
#include "types.hpp"
#include <cstddef>


// 生命外部的分配函数
void* allocate_jetson_memory(size_t size);
void* get_device_pointer(void* host_ptr);


template <size_t PoolSize>
class FramePool{


public:

    /**
     * 在jetson 上，内存条只有一根   host_ptr 是CPU视角的地址，驱动线程用这个指针，往内存里memcpy 雷达数据
     * dev_ptr 是GPU上的地址
     * 
    */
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
        free_head_ = 0; free_tail_ = PoolSize;  //简单的伪环形逻辑
        ready_head_ = 0; ready_tail_ = 0;

    }

    // 生产者： 获取一个可写的slot ，就是用来看分配的内存有没有空缺，要准备开始分配内存了
    // 就是用来抢占资源的。从空闲堆中划拉一个给自己用
    Slot* acquire_free(){
        // 看一眼头在哪
        // std::memoty_order_release 用来保证完整性。读到的是一个完整的64位整数
        // std::memory_order_relaxed 可能就是比较随意吧
        size_t h = free_head_.load(std::memory_order_relaxed);


        // 看一眼尾巴在哪
        // 如果h 等于尾巴节点，表示 剩下的内存不够了  直接返回nullptr
        if (h == free_tail_.load(std::memory_order_acquire)) return nullptr; // 满

        // 拿出ID, 算出对应的数组下标，取出 slot 指针
        int idx = free_indices_[h% PoolSize]; // 简化逻辑

        // 占位 把头往前移一步，宣告这个块归我了
        free_head_.store(h+1, std::memory_order_release);
        return &slots_[idx];

    }


    // 生产者：发布  驱动程序填好数据后，告诉算法，这块内存我写好了，挂到了待处理队列上，你拿去用吧
    // memcpy 完成，准备把数据推给下游
    void produce(Slot* s){
        // 查尾巴： 看一眼就绪队列的尾巴在哪
        size_t t = ready_tail_.load(std::memory_order_relaxed);
        
        // 挂号，把处理好的Slot ID 放到队列尾部
        // 也就是把箱子号码放到传送带上
        ready_indices_[t % PoolSize] = s->id;

        // 3. 推进：尾巴往前移一步，正式发布
        // 为什么 release？这是最关键的屏障！
        // 它对 CPU 喊话：“在我把 ready_tail 加 1 之前，上面的步骤 2 (挂号) 
        // 以及函数外面那个 memcpy 写数据的操作，必须全部确确实实地做完！”
        // 这样消费者看到 tail 变了时，数据绝对是完整的。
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
    /***
     * 先解释下为什么这里要用原子操作
     * 
     * 因为这个程序有两个线程再同时访问
     * 线程A(driver): 在改写free_head 把空闲块拿走
     * 线程B(algo): 在读取free_head 看看还有没有空闲块
     * i++ 主要分为三步进行操作：1、CPU把i从内存读取到寄存器中  2、CPU在寄存器里面把值加到1  3、CPU把新的值写回内存
     * 
     * 如果没有锁 A 线程才进行到上述过程中的第二步(应该是2)，B线程就进来读取某个值（读取到1）
     * 
     * 
     * 
     * 
     * **/
    std::atomic<size_t> free_head, free_tail_;
    std::atomic<size_t> ready_head_, ready_tail_;



};










