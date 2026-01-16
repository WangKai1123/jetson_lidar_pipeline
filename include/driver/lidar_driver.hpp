#pragma once
#include <atomic>
#include <thread>
#include <string>
#include "../core/ring_buffer.hpp"


// 前置声明，避免循环依赖
// 假设我们的 RingBuffer 是针对4帧的
using LidarFramePool = FramePool<4>;



class LidarDriver{


public:
    //构造函数：必须传入全局唯一的内存池指针
    explicit LidarDriver(LidarFramePool* pool);
    ~LidarDriver();




    
}




