/* RKNN 模型装载、图像预处理和装甲板推理接口
 * 输出使用 auto_aim::Armor，图像坐标对应输入原图
 */
#ifndef AUTO_AIM_RKNN_YOLO_HPP
#define AUTO_AIM_RKNN_YOLO_HPP

#include "auto_aim/armor.hpp"

#include <rknn_api.h>

#include <cstdint>
#include <string>
#include <vector>

namespace auto_aim
{
class RknnYolo
{
public:
    /**
     * @brief 从指定文件加载 RKNN 模型
     *
     * @param model_path RKNN 模型文件路径
     * @return 无返回值
     */
    explicit RknnYolo(const std::string &model_path);

    /**
     * @brief 释放 RKNN 推理上下文
     *
     * @return 无返回值
     */
    ~RknnYolo();

    RknnYolo(const RknnYolo &) = delete;
    RknnYolo &operator=(const RknnYolo &) = delete;

    /**
     * @brief 检测图像中的装甲板
     *
     * @param bgr_image 输入 BGR 图像，调用方保证非空三通道图像
     * @param inference_ms NPU 单次推理耗时，单位：ms
     * @return std::vector<Armor> 原图坐标系下的检测结果
     */
    std::vector<Armor> Detect(const cv::Mat &bgr_image, double &inference_ms);

private:
    static constexpr uint32_t kInputElements = 640U * 640U * 3U;
    static constexpr uint32_t kCandidateCount = 25200U;
    static constexpr uint32_t kFeatureCount = 22U;

    rknn_context context_ = 0;
    bool initialized_ = false;
    std::vector<uint8_t> model_data_;
    cv::Mat canvas_;              /* 640×640 BGR 复用画布 */
    cv::Mat rgb_;                 /* 640×640 RGB 复用画布 */
    cv::Mat half_input_;          /* 640×640×3 FLOAT16 NHWC 输入缓冲 */
    uint32_t scaled_width_ = 0U;  /* 当前缩放区域宽度，单位：像素 */
    uint32_t scaled_height_ = 0U; /* 当前缩放区域高度，单位：像素 */

    /**
     * @brief 解码模型的 FLOAT16 输出并筛选装甲板
     *
     * @param output 模型原生 FLOAT16 输出缓冲区
     * @param bgr_image 输入 BGR 图像
     * @return std::vector<Armor> 原图坐标系下的检测结果
     */
    std::vector<Armor> Decode(const uint16_t *output, const cv::Mat &bgr_image);
};
}

#endif
