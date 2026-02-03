#pragma once

#include "../core/types.hpp"

// 在 GPU 上对一帧点云做预处理/检测
void run_detection(const PointCloudFrame* d_frame);

