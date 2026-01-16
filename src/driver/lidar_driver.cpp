#include "../../include/driver/lidar_driver.hpp"
#include <iostream>
#include <chrono>
#include <cstring> // for memcpy
#include <cmath>   // for sin/cos simulation

LidarDriver::LidarDriver(LidarFramePool* pool)
    : pool_(pool), running_(false){

}


LidarDriver::~LidarDriver(){
    stop();
}


bool LidarDriver::init(const std::string& device_ip, int port){
    // 这里调用SDK 的初始化代码
    std::cout << "[Driver] Initialized LiDAR at " << device_ip << ":" << port << std::endl;
    return true;
}

void LidarDriver::start(){

    if(running_) return ;
    running_=true;

    // 启动线程，绑定到driver_loop 函数
    driver_thread_ = std::thread(&LidarDriver::driver_loop, this);
    std::cout << "[Driver] Thread started." << std::endl;

}



void LidarDriver::stop(){

    if (running_) return ;
    running_ = false;
    if (driver_thread_.joinable()){
        driver_thread_.join();
    }
    std::cout << "[Driver] Thread stopped." << std::endl;
}






