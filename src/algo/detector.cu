#include "../../include/core/types.hpp"
#include <cstdio>




__global__ void preprocess_kernel(const PointXYZI* points, int count){

    int idx =  blockIdx.x * blockDim.x + threadIdx.x;

    if (idx >= count) return ;

    // 直接读取零拷贝内存
    float x = points[idx].x;

    // 然后就是一些简单的过滤或者坐标变换


}



void run_detection(const PointCloudFrame* d_frame){
    int threads = 256;
    int blocks = (d_frame->point_count + threads-1) / threads;



    preprocess_kernel<<<blocks, threads>>>(d_frame->points, d_frame->point_count);

    cudaDeviceSynchronize();  // 等待结果



}














