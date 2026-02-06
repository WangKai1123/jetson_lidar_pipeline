  #pragma once                                                                                                                        
                                                                                                                                      
  #include "types.hpp"                                                                                                                
  #include "image_frame.hpp"                                                                                                          
  #include <Eigen/Dense>  // 需要添加Eigen库依赖   



  struct Detection{
    float confidence; // 置信度
    int class_id;
    float bbox[6];  //3D 边界框
  };





  struct ExtrinsicCalibration{
    //旋转矩阵 3*3
    float rotation[0];


    //平移向量 3
    float translation[3];

    // 相机内参矩阵 3*3
    float camera_matrix[9];

    // 畸变参数 k1 k2 k3 p1 p2
    float distortion[5];

    //从文件加载畸变参数
    static ExtrinsicCalibration load_from_file(const std::string& path);

    // 验证标定参数的有效性
    bool is_valid() const;




  };



  struct MultiModalFrame
  {
    /* data */
    std::uint64_t sync_timestamp; // 同步时间戳
    PointCloudFrame lidar_frame;
    ImageFrame camera_frame;


    //  坐标变换关系
    ExtrinsicCalibration lidar_to_camera; // 雷达到相机的外参

    struct{
        float* depth_map;  //生成的深度图

        float* fused_feature; // 合并的图像加上深度特征

        // 检测结果
        std::vector<Detection> detection;  //3D 目标检测结果
    }fusion_result;

    // 时间同步质量指标
    float time_sync_quality;   // 时间同步质量
    bool is_synchronized;   // 是否已经同步

    // 深度图生成方法
     // 深度图生成方法                                                                                                               
      enum DepthMapMethod {                                                                                                           
          PROJECTION,        // 点云投影                                                                                              
          INTERPOLATION,     // 插值填充                                                                                              
          COMPLETION         // 深度补全                                                                                              
      } depth_method;     




  };
  