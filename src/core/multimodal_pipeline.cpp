#include "../../include/core/multimodal_pipeline.hpp"                                                                               
#include <iostream>                                                                                                                 
#include <algorithm>  



MultimodalPipeline::MultimodalPipeline(): frame_pool_(), stats_(), calibration_(){
    // 初始化标定参数
    calibration_ = ExtrinsicCalibration::load_from_file("default_calib.yaml");
}




  bool MultimodalPipeline::start(const std::string& lidar_ip, int lidar_port,                                                         
                                const std::string& camera_id,                                                                         
                                const std::string& calibration_file) {                                                                
      if (running_.load()) return true;                                                                                               
                                                                                                                                      
      // 1. 加载标定文件                                                                                                              
      if (!calibration_file.empty()) {                                                                                                
          calibration_ = ExtrinsicCalibration::load_from_file(calibration_file);                                                      
          if (!calibration_.is_valid()) {                                                                                             
              std::cerr << "[Pipeline] Invalid calibration file" << std::endl;                                                        
              return false;                                                                                                           
          }                                                                                                                           
      }                                                                                                                               
                                                                                                                                      
      // 2. 初始化传感器驱动                                                                                                          
      lidar_driver_ = std::make_unique<LidarDriver>(&frame_pool_, &stats_);                                                           
      camera_driver_ = std::make_unique<CameraDriver>(&frame_pool_, &stats_);                                                         
                                                                                                                                      
      if (!lidar_driver_->init(lidar_ip, lidar_port)) {                                                                               
          std::cerr << "[Pipeline] Failed to init lidar" << std::endl;                                                                
          return false;                                                                                                               
      }                                                                                                                               
                                                                                                                                      
      if (!camera_driver_->init(camera_id, calibration_)) {                                                                           
          std::cerr << "[Pipeline] Failed to init camera" << std::endl;                                                               
          return false;                                                                                                               
      }                                                                                                                               
                                                                                                                                      
      // 3. 设置硬件同步（如果支持）                                                                                                  
      camera_driver_->set_trigger_mode(true);                                                                                         
                                                                                                                                      
      // 4. 启动传感器                                                                                                                
      running_.store(true);                                                                                                           
      lidar_driver_->start();                                                                                                         
      camera_driver_->start();                                                                                                        
                                                                                                                                      
      // 5. 启动处理线程                                                                                                              
      fusion_thread_ = std::thread(&MultimodalPipeline::fusion_loop, this);                                                           
      sync_monitor_thread_ = std::thread(&MultimodalPipeline::sync_monitor_loop, this);                                               
                                                                                                                                      
      std::cout << "[MultimodalPipeline] Started with calibration: "                                                                  
                << (calibration_.is_valid() ? "valid" : "default") << std::endl;                                                      
      return true;                                                                                                                    
  }                                                                                                                                   
                                                                                                                                      
  void MultimodalPipeline::fusion_loop() {                                                                                            
      while (running_.load()) {                                                                                                       
          // 1. 获取多模态帧                                                                                                          
          auto slot = frame_pool_.consume();                                                                                          
          if (!slot) {                                                                                                                
              std::this_thread::sleep_for(std::chrono::milliseconds(2));                                                              
              continue;                                                                                                               
          }                                                                                                                           
                                                                                                                                      
          // 2. 检查时间同步质量                                                                                                      
          MultiModalFrame* frame = slot->host_ptr;                                                                                    
          if (!frame->is_synchronized || frame->time_sync_quality < 0.8f) {                                                           
              // 同步质量差，尝试软件同步                                                                                             
              if (!synchronize_frames()) {                                                                                            
                  std::cerr << "[Fusion] Frame synchronization failed" << std::endl;                                                  
                  frame_pool_.release(slot);                                                                                          
                  continue;                                                                                                           
              }                                                                                                                       
          }                                                                                                                           
                                                                                                                                      
          // 3. 执行融合处理                                                                                                          
          //fuse_multimodal_data(slot->dev_ptr);                                                                                        
                                                                                                                                      
          // 4. 更新统计信息                                                                                                          
          stats_.processed_frames.fetch_add(1);                                                                                       
                                                                                                                                      
          // 5. 释放帧                                                                                                                
          frame_pool_.release(slot);                                                                                                  
                                                                                                                                      
          // 调试输出                                                                                                                 
          static int frame_count = 0;                                                                                                 
          if (frame_count++ % 30 == 0) {  // 每30帧输出一次                                                                           
              std::cout << "[Fusion] Processed frame " << frame_count                                                                 
                        << ", sync quality: " << frame->time_sync_quality                                                             
                        << std::endl;                                                                                                 
          }                                                                                                                           
      }                                                                                                                               
  }                                                                                                                                   
                                                                                                                                      
  bool MultimodalPipeline::synchronize_frames() {                                                                                     
      std::lock_guard<std::mutex> lock(buffer_mutex_);                                                                                
                                                                                                                                      
      if (frame_buffer_.size() < 2) {                                                                                                 
          return false;  // 缓冲不足                                                                                                  
      }                                                                                                                               
                                                                                                                                      
      // 简单的时间最近邻匹配算法                                                                                                     
      auto& lidar_frame = frame_buffer_[0].lidar_frame;                                                                               
      auto& camera_frame = frame_buffer_[0].camera_frame;                                                                             
                                                                                                                                      
      // 寻找时间最接近的帧对                                                                                                         
      std::uint64_t time_diff = std::abs(                                                                                             
          static_cast<int64_t>(lidar_frame.timestamp - camera_frame.timestamp));                                                      
                                                                                                                                      
      // 阈值检查（例如：< 10ms 认为同步良好）                                                                                        
      const std::uint64_t SYNC_THRESHOLD_US = 10000;  // 10ms                                                                         
                                                                                                                                      
      if (time_diff < SYNC_THRESHOLD_US) {                                                                                            
          frame_buffer_[0].is_synced = true;                                                                                          
          frame_buffer_[0].sync_timestamp = (lidar_frame.timestamp +                                                                  
                                            camera_frame.timestamp) / 2;                                                              
                                                                                                                                      
          // 计算同步质量                                                                                                             
          float quality = 1.0f - static_cast<float>(time_diff) / SYNC_THRESHOLD_US;                                                   
          sync_quality_.store(quality);                                                                                               
                                                                                                                                      
          return true;                                                                                                                
      }                                                                                                                               
                                                                                                                                      
      return false;                                                                                                                   
  }                                                                                                                                   
                                                                                                                                      
  void MultimodalPipeline::sync_monitor_loop() {                                                                                      
      while (running_.load()) {                                                                                                       
          // 监控时间同步质量                                                                                                         
          float current_quality = sync_quality_.load();                                                                               
                                                                                                                                      
          if (current_quality < 0.5f) {                                                                                               
              std::cerr << "[SyncMonitor] Low synchronization quality: "                                                              
                        << current_quality << std::endl;                                                                              
                                                                                                                                      
              // 触发重新标定或调整                                                                                                   
              if (current_quality < 0.3f) {                                                                                           
                  // 严重不同步，可能需要重启传感器                                                                                   
                  std::cerr << "[SyncMonitor] Critical sync loss, considering reset"                                                  
                            << std::endl;                                                                                             
              }                                                                                                                       
          }                                                                                                                           
                                                                                                                                      
          std::this_thread::sleep_for(std::chrono::seconds(5));                                                                       
      }                                                                                                                               
  }   



