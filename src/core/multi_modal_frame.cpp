#include "../../include/core/multi_modal_frame.hpp"

#include <iostream>                                                                                                                 
#include <algorithm> 



// 从文件加载标定参数
  ExtrinsicCalibration ExtrinsicCalibration::load_from_file(const std::string& path) {
      ExtrinsicCalibration calib;
      // 实现文件加载逻辑
      // 暂时返回默认值
      return calib;
  }

  // 验证标定参数有效性
  bool ExtrinsicCalibration::is_valid() const {
      // 简单实现：检查旋转矩阵和平移向量
      // 暂时返回 true
      return true;
  }