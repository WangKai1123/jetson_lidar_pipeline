#include <thread>
#include <chrono>
#include <iostream>
#include "core/ring_buffer.hpp"
#include "algo/detector.hpp"



// 实例化一个全局池，缓冲4帧
FramePool<4> g_pool
std::atomic<bool> g_running(true)




void driver_thread_func(){
    int frame_count = 0;
    while(g_running){
        // 申请内存
        auto slot = g_pool.acquire_free();
        if (!slot){
            std::cerr << "Warning: Pool exhausted, dropping frame!" << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        // 模拟填充数据 （CPU写入）
        slot->host_ptr->point_count = 100000;
        slot->host_ptr->timestamp = frame_count++;

        // 实际驱动中，这里会是一个memcpy 或者data copy loop
        for(int i=0;i<100;++i){
            slot->host_ptr->points[i].x = 1.0f *i;
        }
        // 提交
        g_pool.produce(slot);

        //模拟10hz频率
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }
}


void algo_thread_func(){
    while(g_running){
        // 获取数据
        auto slot = g_pool.consume();
        if(!slot){
            // 避免忙等待占用CPU 稍微yield 一下
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }



        // GPU 处理 （零拷贝）
        run_detection(slot->dev_ptr);

        // 归还内存
        g_pool.release(slot)






    }
}


int main(){
    std::cout << "Starting Jetson Lidar Pipeline..." << std::endl;
    std::thread driver(driver_thread_func);
    std::thread algo(algo_thread_func);

    driver.join();
    algo.join();

    return 0;
}




