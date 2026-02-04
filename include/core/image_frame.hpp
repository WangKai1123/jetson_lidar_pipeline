#pragma once




#include <cstdint>
#include <cstddef>





namespace sensor_config
{
    
    constexpr int CAMERA_WIDTH=1920;
    constexpr int CAMERA_HEIGHT=1080;
    constexpr int CAMEAR_CHANNELS=3;
    constexpr float CAMERA_FOS=30.0f;
} // namespace sensor_config


struct image_frame
{
    /* data */

    std::uint64_t timestamp;  // 时间戳
    std::uint32_t width;
    std::uint32_t height;
    std::uint32_t channels;

    //性能分析时间戳
    std::uint64_t capture_time_us;
    std::uint64_t process_time_us;

    // 图像数据  width*height*channel
    unsigned char* data;

    // 预处理后的特征图
    float* features;
};





