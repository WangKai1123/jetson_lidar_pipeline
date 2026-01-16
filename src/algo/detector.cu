#include "../../include/core/types.hpp"
#include <cstdio>



void run_detection(const PointCloudFrame* d_frame){
    int threads = 256;
    int blocks = (d_frame->point_count + threads-1) / threads;



    preprocess_kernel<<<blocks, threads>>>(d_frame->points, d_frame->point_count);

    cudaDeviceSynchronize();  // 等待结果



}














