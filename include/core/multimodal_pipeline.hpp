  #pragma once                                                                                                                        
                                                                                                                                      
  #include <atomic>                                                                                                                   
  #include <thread>                                                                                                                   
  #include <memory>         
  #include <mutex>                                                                                                          
  #include "multi_modal_ring_buffer.hpp"                                                                                              
  #include "stats.hpp"                                                                                                                
  #include "../driver/lidar_driver.hpp"                                                                                               
  #include "../driver/camera_driver.hpp"                                                                                              
//   #include "../algo/fusion_processor.hpp"                                                                                             
                                                                                                                                      
  /**                                                                                                                                 
   * 多模态传感器融合流水线                                                                                                           
   *                                                                                                                                  
   * 管理激光雷达和相机的同步采集、处理和数据融合                                                                                     
   */      



   class MultimodalPipeline{


    public:
        using FramePoolT = MultiModalFramePool<4>;

        MultimodalPipeline();
        ~MultimodalPipeline();


        // 初始化并启动
        bool start(const std::string& lidar_ip, int lidar_port, const std::string& camera_id, const std::string& calibration_file);


        // 停止
        void stop();

        // 运行一段时间
        void run_for(std::chrono::seconds duration);

        // 获取统计信息
        const lidar_stats::PipelineStats& stats() const {return stats_;}

        // 时间同步质量监控
        float get_sync_quality() const {return 0.0f ;}


    private:
        void fusion_loop();   // 融合处理线程
        void sync_monitor_loop();  // 时间同步监控线程
        bool synchronize_frames();  // 帧同步算法

        FramePoolT frame_pool_;
        lidar_stats::PipelineStats stats_;

        // 传感器驱动
        std::unique_ptr<LidarDriver> lidar_driver_;
        std::unique_ptr<CameraDriver> camera_driver_;

        // 标定参数
        ExtrinsicCalibration calibration_;

        // 同步控制
        std::atomic<bool> running_{false};
        std::atomic<float> sync_quality_{0.0f};
        std::thread fusion_thread_;
        std::thread sync_monitor_thread_;

        // 帧缓冲区  用于时间同步
        struct SyncedFrame{
            PointCloudFrame lidar_frame;
            ImageFrame camera_frame;
            std::uint64_t sync_timestamp;
            bool is_synced{false};
        };

        std::vector<SyncedFrame> frame_buffer_;
        std::mutex buffer_mutex_;
    };