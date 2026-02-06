#pragma once

#include <atomic>
#include <thread>
#include <string>
#include "../core/image_frame.hpp"
#include "../core/multi_modal_frame.hpp"
#include "../core/multi_modal_ring_buffer.hpp"
#include "../core/stats.hpp"

class CameraDriver{

public:
    CameraDriver(MultiModalFramePool<4>* pool, lidar_stats::PipelineStats* stats);

    ~CameraDriver();

    // 初始化相机
    bool init(const std::string& camera_id,const ExtrinsicCalibration& calib);

    // 启动采集
    void start();

    // 停止采集
    void stop();


    // 设置触发模式  硬件同步
    void set_trigger_mode(bool hardware_sync);



private:
    void camera_loop();
    void capture_image(ImageFrame& frame);
    void hardware_sync_with_lidar();  // 与雷达进行同步

    //模拟模式，生成测试图像
    void generate_test_pattern(ImageFrame& frame, std::uint64_t frame_id);

    MultiModalFramePool<4>& pool_;
    lidar_stats::PipelineStats* stats_;
    std::atomic<bool> running_{false};
    std::thread camera_thread_;

    ExtrinsicCalibration calibration_;
    bool hardware_sync_enabled_{false};
    std::uint64_t sync_pulse_count_{0};


};







