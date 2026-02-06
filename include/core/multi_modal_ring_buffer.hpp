  #pragma once                                                                                                                        
                                                                                                                                      
  #include "multi_modal_frame.hpp"                                                                                                    
  #include "ring_buffer.hpp"      




template<std::size_t PoolSize>
class MultiModalFramePool{

public:
    struct Slot{

      MultiModalFrame* host_ptr; // CPU 写入
      MultiModalFrame* dev_ptr; // GPU 读取
      int id;

      // 分离的内存指针
      PointCloudFrame* lidar_host_ptr;
      ImageFrame* camerea_host_ptr;
      float* depth_map_host_ptr;
      float* fused_features_host_ptr;
    };

    MultiModalFramePool()
      : free_head_(0),
        free_tail_(PoolSize),
        ready_head_(0),
        ready_tail_(0)
    
    {

      for(std::size_t i=0; i<PoolSize; ++i){
        free_indices_[i] = static_cast<int>(i);
      }

      for (std::size_t i=0; i<PoolSize; ++i){

        // 分配多模态的帧内存
        void* raw = allocate_jetson_memory(sizeof(MultiModalFrame));

        slots_[i].host_ptr = static_cast<MultiModalFrame*>(raw);
        slots_[i].dev_ptr = static_cast<MultiModalFrame*>(get_device_pointer(raw));
        slots_[i].id = static_cast<int>(i);

        //为各个组件分配独立内存
        allocate_component_memory(slots_[i]);

      }
    }

    ~MultiModalFramePool(){
      for(std::size_t i=0; i<PoolSize; ++i){
        if(slots_[i].host_ptr){
          free_component_memory(slots_[i]);
          free_jetson_memory(slots_[i].host_ptr);
        }
      }
    }

  // 获取一个可以写的 Slot；如果池子暂时用光，返回 nullptr
    Slot* acquire_free() {
        std::size_t h = free_head_.load(std::memory_order_relaxed);
        if (h == free_tail_.load(std::memory_order_acquire)) {
            // 队列空
            return nullptr;
        }

        int idx = free_indices_[h % (PoolSize * 2)];
        free_head_.store(h + 1, std::memory_order_release);
        return &slots_[idx];
    }

    // 将写满的数据发布到"就绪队列"
    void produce(Slot* s) {
        std::size_t t = ready_tail_.load(std::memory_order_relaxed);
        ready_indices_[t % (PoolSize * 2)] = s->id;
        ready_tail_.store(t + 1, std::memory_order_release);
    }

     // 获取一个待处理的 Slot；如果当前没有新数据，返回 nullptr
  Slot* consume() {
      std::size_t h = ready_head_.load(std::memory_order_relaxed);
      if (h == ready_tail_.load(std::memory_order_acquire)) {
          // 队列空
          return nullptr;
      }

      int idx = ready_indices_[h % (PoolSize * 2)];
      ready_head_.store(h + 1, std::memory_order_release);
      return &slots_[idx];
  }

  // 处理完成后，把 Slot 归还到空闲队列
  void release(Slot* s) {
      std::size_t t = free_tail_.load(std::memory_order_relaxed);
      free_indices_[t % (PoolSize * 2)] = s->id;
      free_tail_.store(t + 1, std::memory_order_release);
  }




private:
    void allocate_component_memory(Slot& slot){
     
      // 为激光雷达分配内存
     
      slot.lidar_host_ptr = static_cast<PointCloudFrame*>(allocate_jetson_memory(sizeof(PointCloudFrame)));
      // 为相机帧分配内存
      slot.camerea_host_ptr = static_cast<ImageFrame*>(allocate_jetson_memory(sizeof(ImageFrame)));
      // 为深度图分配内存

      size_t depth_map_size = sensor_config::CAMERA_HEIGHT * sensor_config::CAMERA_WIDTH*sizeof(float);

      slot.depth_map_host_ptr = static_cast<float*>(allocate_jetson_memory(depth_map_size));


      // 为融合特征分配内存
      size_t feature_size = sensor_config::CAMERA_WIDTH * sensor_config::CAMERA_HEIGHT*(sensor_config::CAMERA_CHANNELS+1)*sizeof(float);
      slot.fused_features_host_ptr = static_cast<float*>(allocate_jetson_memory(feature_size));

    }

    void free_component_memory(Slot& slot){

      if(slot.lidar_host_ptr){
        free_jetson_memory(slot.lidar_host_ptr);
      }
      if(slot.camerea_host_ptr){
        free_jetson_memory(slot.camerea_host_ptr);
      }


      if(slot.depth_map_host_ptr){
        free_jetson_memory(slot.depth_map_host_ptr);
      }

      if(slot.fused_features_host_ptr){
        free_jetson_memory(slot.fused_features_host_ptr);
      }
    }
     Slot slots_[PoolSize];                                                                                                          
      // ... 其他成员与原有FramePool类似
    int free_indices_[PoolSize * 2];
    int ready_indices_[PoolSize * 2];

    std::atomic<std::size_t> free_head_;// 空闲队列头
    std::atomic<std::size_t> free_tail_;   // 空闲队列尾
    std::atomic<std::size_t> ready_head_;  // 就绪队列头
    std::atomic<std::size_t> ready_tail_;  // 就绪队列尾
};







