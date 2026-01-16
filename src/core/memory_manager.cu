#include <cuda_runtime.h>
#include <stdexcept>
#include <iostream>




// 分配 CPU/GPU 共享的零拷贝内存

void* allocate_jetson_memory(size_t size){
    void* ptr = nullptr;
    cudaError_t err = cudaHostAlloc(&ptr, size, cudaHostAllocMapped | cudaHostAllocWriteCombined);
    if(err != cudaSuccess){
        throw std::runtime_error("CUDA Memory Alloc Failed: "+ std::string(cudaGetErrorString(err)));
    }
    return ptr;
}


void free_jetson_memoty(void* ptr){
    cudaFreeHost(ptr);
}


void* get_device_pointer(void* host_ptr){
    void* dev_ptr = nullptr;
    cudaHostGetDevicePointer(&dev_ptr, host_ptr,0);
    return dev_ptr;
}
