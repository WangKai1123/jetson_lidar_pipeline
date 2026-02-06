/**                                                                                                                                 
   * 多传感器融合处理器                                                                                                               
   *                                                                                                                                  
   * 主要功能：                                                                                                                       
   * 1. 点云投影生成深度图                                                                                                            
   * 2. RGB-D特征提取                                                                                                                 
   * 3. 多模态特征融合                                                                                                                
   * 4. 3D目标检测                                                                                                                    
   */                                                                                                                                 
                                                                                                                                      
  #include "../../include/core/multi_modal_frame.hpp"                                                                                 
  #include <cuda_runtime.h>                                                                                                           
  #include <math.h>                                                                                                                   
                                                                                                                                      
  // 核函数：将点云投影到图像平面生成深度图    
  __device__ void atomicMinFloat(float* address, float val);                                                                                       
  __global__ void project_pointcloud_to_depth_kernel(                                                                                 
      const PointXYZI* points,         // 输入点云                                                                                    
      int point_count,                 // 点数量                                                                                      
      float* depth_map,                // 输出深度图                                                                                  
      int width, int height,           // 图像尺寸                                                                                    
      const float* rotation,           // 旋转矩阵 (3x3)                                                                              
      const float* translation,        // 平移向量 (3x1)                                                                              
      const float* camera_matrix,      // 相机内参 (3x3)                                                                              
      const float* distortion,         // 畸变系数 (5)                                                                                
      float min_depth, float max_depth // 深度范围                                                                                    
  ) {                                                                                                                                 
      int idx = blockIdx.x * blockDim.x + threadIdx.x;                                                                                
      if (idx >= point_count) return;                                                                                                 
                                                                                                                                      
      PointXYZI point = points[idx];                                                                                                  
                                                                                                                                      
      // 1. 应用外参变换：点云坐标系 -> 相机坐标系                                                                                    
      float x_cam = rotation[0] * point.x + rotation[1] * point.y +                                                                   
                    rotation[2] * point.z + translation[0];                                                                           
      float y_cam = rotation[3] * point.x + rotation[4] * point.y +                                                                   
                    rotation[5] * point.z + translation[1];                                                                           
      float z_cam = rotation[6] * point.x + rotation[7] * point.y +                                                                   
                    rotation[8] * point.z + translation[2];                                                                           
                                                                                                                                      
      // 2. 透视投影：相机坐标系 -> 图像平面                                                                                          
      if (z_cam > 0.1f) {  // 避免除以零和负深度                                                                                      
          float x_proj = x_cam / z_cam;                                                                                               
          float y_proj = y_cam / z_cam;                                                                                               
                                                                                                                                      
          // 3. 应用相机内参                                                                                                          
          float u = camera_matrix[0] * x_proj + camera_matrix[1] * y_proj +                                                           
                    camera_matrix[2];                                                                                                 
          float v = camera_matrix[3] * x_proj + camera_matrix[4] * y_proj +                                                           
                    camera_matrix[5];                                                                                                 
                                                                                                                                      
          // 4. 畸变校正（简化的径向畸变模型）                                                                                        
          float r2 = x_proj * x_proj + y_proj * y_proj;                                                                               
          float distortion_factor = 1.0f + distortion[0] * r2 +                                                                       
                                    distortion[1] * r2 * r2;                                                                          
          u *= distortion_factor;                                                                                                     
          v *= distortion_factor;                                                                                                     
                                                                                                                                      
          // 5. 像素坐标转换                                                                                                          
          int pixel_x = static_cast<int>(u + 0.5f);                                                                                   
          int pixel_y = static_cast<int>(v + 0.5f);                                                                                   
                                                                                                                                      
          // 6. 边界检查并写入深度图                                                                                                  
          if (pixel_x >= 0 && pixel_x < width &&                                                                                      
              pixel_y >= 0 && pixel_y < height) {                                                                                     
              float depth = z_cam;  // 相机坐标系下的深度                                                                             
                                                                                                                                      
              // 深度范围过滤                                                                                                         
              if (depth >= min_depth && depth <= max_depth) {                                                                         
                  int pixel_idx = pixel_y * width + pixel_x;                                                                          
                                                                                                                                      
                  // 原子操作确保最近的点（最小深度）被保留                                                                           
                  atomicMinFloat(&depth_map[pixel_idx], depth);                                                                       
              }                                                                                                                       
          }                                                                                                                           
      }                                                                                                                               
  }            
  
  

    // 辅助函数：原子浮点数最小值操作                                                                                                   
  __device__ void atomicMinFloat(float* address, float val) {                                                                         
      int* address_as_int = (int*)address;                                                                                            
      int old = *address_as_int;                                                                                                      
      int assumed;                                                                                                                    
                                                                                                                                      
      do {                                                                                                                            
          assumed = old;                                                                                                              
          old = atomicCAS(address_as_int, assumed,                                                                                    
                         __float_as_int(fminf(val, __int_as_float(assumed))));                                                        
      } while (assumed != old);                                                                                                       
  }                                                                                                                                   
     


  // 核函数：RGB-D特征提取（将RGB图像和深度图合并为4通道特征）                                                                        
  __global__ void extract_rgbd_features_kernel(                                                                                       
      const unsigned char* rgb_image,  // RGB图像 (H×W×3)                                                                             
      const float* depth_map,          // 深度图 (H×W)                                                                                
      float* rgbd_features,            // 输出特征 (H×W×4)                                                                            
      int width, int height,                                                                                                          
      float depth_scale               // 深度缩放因子                                                                                 
  ) {                                                                                                                                 
      int x = blockIdx.x * blockDim.x + threadIdx.x;                                                                                  
      int y = blockIdx.y * blockDim.y + threadIdx.y;                                                                                  
                                                                                                                                      
      if (x >= width || y >= height) return;                                                                                          
                                                                                                                                      
      int pixel_idx = y * width + x;                                                                                                  
      int rgb_idx = pixel_idx * 3;  // 3通道                                                                                          
                                                                                                                                      
      // 1. 提取RGB特征（归一化到[0,1]）                                                                                              
      float r = static_cast<float>(rgb_image[rgb_idx + 0]) / 255.0f;                                                                  
      float g = static_cast<float>(rgb_image[rgb_idx + 1]) / 255.0f;                                                                  
      float b = static_cast<float>(rgb_image[rgb_idx + 2]) / 255.0f;                                                                  
                                                                                                                                      
      // 2. 提取深度特征（归一化）                                                                                                    
      float depth = depth_map[pixel_idx];                                                                                             
      float depth_norm = depth * depth_scale;  // 例如：depth_scale = 0.001 (mm->m)                                                   
                                                                                                                                      
      // 3. 合并为4通道特征                                                                                                           
      int feature_idx = pixel_idx * 4;  // 4通道 (RGB+D)                                                                              
      rgbd_features[feature_idx + 0] = r;                                                                                             
      rgbd_features[feature_idx + 1] = g;                                                                                             
      rgbd_features[feature_idx + 2] = b;                                                                                             
      rgbd_features[feature_idx + 3] = depth_norm;                                                                                    
                                                                                                                                      
      // 可选：计算梯度特征                                                                                                           
      if (x > 0 && x < width - 1 && y > 0 && y < height - 1) {                                                                        
          // 深度梯度                                                                                                                 
          float dx = depth_map[pixel_idx + 1] - depth_map[pixel_idx - 1];                                                             
          float dy = depth_map[pixel_idx + width] - depth_map[pixel_idx - width];                                                     
          float depth_gradient = sqrtf(dx * dx + dy * dy);                                                                            
                                                                                                                                      
          // 可以存储在额外的特征通道中                                                                                               
      }                                                                                                                               
  }                      


  // 核函数： 深度补全，填充深度图中的空洞
  __global__ void depth_completion_kernel(float* depth_map, int width, int height, int kernel_size){
    
    int x = blockIdx.x * blockDim.x + threadIdx.x;
    int y = blockIdx.y * blockDim.y + threadIdx.y;

    if (x>=width || y>=height) return;
    
    int idx = y*width +x;

    if(depth_map[idx]<=0.0f){
        float sum = 0.0f;
        int count = 0;

        // 使用周围有效像素的平均值
        // 定义了一个以当前像素为中心的 5*5 区域
        int half_kernel = kernel_size / 2;
        for(int dy = -half_kernel; dy<= half_kernel; ++dy){
            for(int dx = -half_kernel; dx<= half_kernel; ++dx){
                int nx = x+dx;
                int ny = y+dy;

                if(nx>=0 && nx<width && ny>=0 && ny < height){
                    int nidx = ny*width + nx;
                    if(depth_map[nidx] > 0.0f){
                        sum += depth_map[nidx];
                        count ++;
                    }
                }
            }
        }

        if(count>0){
            depth_map[idx] = sum / count;
        }
    }

  }


// 主融合函数

void fuse_multimodal_data(MultiModalFrame* d_frame){
    // 配置cuda 网格和线程块
    dim3 thread_per_block(16,16);
    dim3 num_blocks(
        (sensor_config::CAMERA_WIDTH + thread_per_block.x -1) / thread_per_block.x,
        (sensor_config::CAMERA_HEIGHT + thread_per_block.y-1) / thread_per_block.y
    );





    // 生成深度图
    project_pointcloud_to_depth_kernel<<<(d_frame->lidar_frame.point_count+255)/ 256, 256>>>(
          d_frame->lidar_frame.points,                                                                                                
          d_frame->lidar_frame.point_count,                                                                                           
          d_frame->fusion_result.depth_map,                                                                                           
          sensor_config::CAMERA_WIDTH,                                                                                                
          sensor_config::CAMERA_HEIGHT,                                                                                               
          d_frame->lidar_to_camera.rotation,                                                                                          
          d_frame->lidar_to_camera.translation,                                                                                       
          d_frame->lidar_to_camera.camera_matrix,                                                                                     
          d_frame->lidar_to_camera.distortion,                                                                                        
          0.5f,  // min_depth (米)                                                                                                    
          100.0f // max_depth (米) 
    );

    cudaDeviceSynchronize();

    // 深度补全
    depth_completion_kernel<<<num_blocks, thread_per_block>>>(
        d_frame->fusion_result.depth_map,
        sensor_config::CAMERA_WIDTH,
        sensor_config::CAMERA_HEIGHT,
        5  // 5X5 补全
    );

    cudaDeviceSynchronize();

          // 4. 提取RGB-D特征                                                                                                             
    extract_rgbd_features_kernel<<<num_blocks, thread_per_block>>>(                                                                
          d_frame->camera_frame.data,                                                                                                 
          d_frame->fusion_result.depth_map,                                                                                           
          d_frame->fusion_result.fused_feature,                                                                                      
          sensor_config::CAMERA_WIDTH,                                                                                                
          sensor_config::CAMERA_HEIGHT,                                                                                               
          0.001f  // 深度缩放：mm -> m                                                                                                
      );                                                                                                                              
                                                                                                                                      
    cudaDeviceSynchronize(); 
      // 5. 可选：执行3D目标检测                                                                                                      
      // run_3d_object_detection(d_frame);                                                                                            
                                                                                                                                      
      // 6. 记录处理时间                                                                                                              
      cudaEvent_t start, stop;                                                                                                        
      cudaEventCreate(&start);                                                                                                        
      cudaEventCreate(&stop);                                                                                                         
      cudaEventRecord(start);                                                                                                         
                                                                                                                                      
      // 实际融合处理...                                                                                                              
                                                                                                                                      
      cudaEventRecord(stop);                                                                                                          
      cudaEventSynchronize(stop);                                                                                                     
                                                                                                                                      
      float elapsed_ms = 0;                                                                                                           
      cudaEventElapsedTime(&elapsed_ms, start, stop);                                                                                 
                                                                                                                                      
      // 清理                                                                                                                         
      cudaEventDestroy(start);                                                                                                        
      cudaEventDestroy(stop);   
    
}
