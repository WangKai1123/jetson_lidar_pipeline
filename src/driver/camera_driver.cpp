  #include "../../include/driver/camera_driver.hpp"
  #include <iostream>
  #include <chrono>
  #include <cstring>
  #include <random>
  #include <cmath>  


  CameraDriver::CameraDriver(MultiModalFramePool<4>* pool, lidar_stats::PipelineStats* stats):
  pool_(*pool), stats_(stats), running_(false), hardware_sync_enabled_(false), sync_pulse_count_(0){}


 CameraDriver::~CameraDriver(){
    stop();
 }

  bool CameraDriver::init(const std::string& camera_id, const ExtrinsicCalibration& calib){
    calibration_ = calib;


    // 这里集成相机的SDK 

    std::cout << "[Camera] Initialized with calibration from "
                << (calibration_.is_valid() ? "file" : "default") << std::endl;                                                         
      return true;    
  }

  // 设置触发模式
  void CameraDriver::set_trigger_mode(bool hardware_sync) {
      hardware_sync_enabled_ = hardware_sync;
  }

  // 启动采集
  void CameraDriver::start() {
      if (running_) return;
      running_ = true;
      camera_thread_ = std::thread(&CameraDriver::camera_loop, this);
  }


  void CameraDriver::stop(){
    if (running_) return;
    running_ = false;
    if(camera_thread_.joinable()){
        camera_thread_.join();
    }

  }


   void CameraDriver::camera_loop() {
    std::uint64_t frame_count = 0;

    while(running_){
        if(hardware_sync_enabled_){
            hardware_sync_with_lidar();  //等待雷达触发信号
        }

        // 获取一个多模态帧槽位
        auto slot = pool_.acquire_free();

        if(!slot){
            if(stats_){
                stats_->dropped_frames.fetch_add(1);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

    // 捕获图像
    auto now = std::chrono::steady_clock::now();
    auto timestamp = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()).count();

    ImageFrame& image_frame  =slot->host_ptr->camera_frame;
    image_frame.timestamp = timestamp;
    image_frame.capture_time_us = timestamp;
    image_frame.width = sensor_config::CAMERA_WIDTH;
    image_frame.height = sensor_config::CAMERA_HEIGHT;
    image_frame.channels = sensor_config::CAMERA_CHANNELS;

    // 填充图像数据
    if(calibration_.is_valid()){
        // 真实相机捕获
        capture_image(image_frame);
    }else{
        generate_test_pattern(image_frame, frame_count);
    }

    // 设置时间同步信息
    slot->host_ptr->sync_timestamp = timestamp;
    slot->host_ptr->lidar_to_camera = calibration_;

    // 发布到就绪队列
    pool_.produce(slot);

    frame_count++;

    //控制频率
    std::this_thread::sleep_for(std::chrono::microseconds(33));
    }
  }



  void CameraDriver::generate_test_pattern(ImageFrame& frame, std::uint64_t frame_id){
    // 分配图像内存
    if(! frame.data){
        size_t data_size = frame.width*frame.height*frame.channels;
        frame.data = static_cast<unsigned char*>(
            allocate_jetson_memory(data_size));

    }
    // 生成简单的测试图案
    for(int y = 0; y< frame.height; ++y){
        for(int x =0; x< frame.width; ++x){
            int idx = (y*frame.width+x) * frame.channels;


            // 随时间变化的图案
            float phase = (frame_id % 60) / 60.0f * 2 * M_PI; 
            float pattern = 0.5f + 0.5f * sin(x * 0.01f + phase);     

            frame.data[idx + 0] = static_cast<unsigned char>(pattern * 255);     // R                                               
            frame.data[idx + 1] = static_cast<unsigned char>((1 - pattern) * 255); // G                                             
            frame.data[idx + 2] = static_cast<unsigned char>(128);               // B      


             // 添加一些特征（模拟物体）                                                                                             
            if (x > 400 && x < 600 && y > 300 && y < 500) {                                                                         
                  frame.data[idx + 0] = 255;  // 红色方块                                                                             
                  frame.data[idx + 1] = 0;                                                                                            
                  frame.data[idx + 2] = 0;                                                                                            
              }             

        }
    }


  }


  void CameraDriver::hardware_sync_with_lidar(){
    // 等待雷达触发信号，暂时简单实现
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }


  void CameraDriver::capture_image(ImageFrame& frame){
    // 真实的相机捕获逻辑，这里暂时生成虚拟的
    generate_test_pattern(frame, sync_pulse_count_);
  }