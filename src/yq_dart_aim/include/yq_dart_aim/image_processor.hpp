#pragma once

#include <opencv2/core.hpp>
#include "common/types.hpp"
#include "common/constants.hpp"

namespace yq_dart_aim {

// 图像处理参数（真实值来自 params.yaml / 参数注册表，这里只是兜底默认值）
struct ImageProcessParams {
    int crop_width = 1280;
    int crop_height = 720;
    int h_min = 35;
    int s_min = 75;
    int v_min = 50;
    int h_max = 80;
    int s_max = 255;
    int v_max = 255;
    int morph_kernel_size = 3;
    int morph_dilate_kernel_size = 5;
};

class ImageProcessor {
public:
    ImageProcessor() = default;

    // 处理已裁剪的图像（跳过裁剪步骤）
    cv::Mat processCropped(const cv::Mat& cropped, const ImageProcessParams& params);

    // 裁剪中心区域（返回 ROI 视图，零拷贝）
    cv::Mat cropCenter(const cv::Mat& src, int width, int height);

    // HSV 阈值分割（公开出来便于单测）。
    // h_min > h_max 时按红色回绕处理（OpenCV 的 H 范围 0~180，红色横跨 0 点）：
    // 取 [h_min,180] ∪ [0,h_max] 两段并集；以前这种配置会直接得到全黑掩膜。
    static cv::Mat thresholdHsv(const cv::Mat& hsv, const ImageProcessParams& params);

private:
    // 形态学处理：开运算去噪 + 膨胀连接
    cv::Mat applyMorphology(const cv::Mat& mask, int open_size, int dilate_size);
};

}  // namespace yq_dart_aim
