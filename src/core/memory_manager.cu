#include <cuda_runtime.h>
#include <stdexcept>
#include <iostream>
#include <string>

// 分配 CPU/GPU 共享的零拷贝内存
void* allocate_jetson_memory(std::size_t size) {
    void* ptr = nullptr;

    // 关键参数配置！
    // cudaHostAllocMapped:
    //    这块 CPU 内存映射给 GPU 用（GPU 可以直接访问）。
    //
    // cudaHostAllocWriteCombined:
    //    优化 CPU 写入带宽（适合“多写少读”的场景）。
    unsigned int flags = cudaHostAllocMapped | cudaHostAllocWriteCombined;

    // 调用 CUDA API 分配 pinned / zero-copy 内存
    // CUDA运行时分配 pinned/zero-copy 内存                                                                                   
    // 内存物理上位于CPU可访问区域                                                                                            
    // 同时映射到GPU地址空间
    cudaError_t err = cudaHostAlloc(&ptr, size, flags);
    if (err != cudaSuccess) {
        throw std::runtime_error(
            std::string("CUDA Memory Alloc Failed: ") +
            cudaGetErrorString(err)
        );
    }
    // 分配失败，返回错误信息和内存地址
    return ptr;
}

// 拿到 GPU 视角下的指针
void* get_device_pointer(void* host_ptr) {
    void* dev_ptr = nullptr;
    cudaError_t err = cudaHostGetDevicePointer(&dev_ptr, host_ptr, 0);
    if (err != cudaSuccess) {
        throw std::runtime_error(
            std::string("CUDA GetDevicePointer Failed: ") +
            cudaGetErrorString(err)
        );
    }
    return dev_ptr;
}

// 释放 Jetson 上分配的 pinned / zero-copy 内存
void free_jetson_memory(void* ptr) {
    if (!ptr) return;
    cudaError_t err = cudaFreeHost(ptr);
    if (err != cudaSuccess) {
        std::cerr << "CUDA FreeHost Failed: " << cudaGetErrorString(err) << std::endl;
    }
}

