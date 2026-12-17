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

    /**
     * @brief 执行图像预处理和 RKNN 推理
     *
     * @param bgr_image 输入 BGR 图像
     * @param inference_ms NPU 单次推理耗时，单位：ms
     * @return std::vector<float> 模型输出张量
     */
    std::vector<float> Infer(const cv::Mat &bgr_image, double &inference_ms);

    /**
     * @brief 解码模型输出并筛选装甲板
     *
     * @param output 模型输出张量
     * @param bgr_image 输入 BGR 图像
     * @return std::vector<Armor> 原图坐标系下的检测结果
     */
    std::vector<Armor> Decode(const std::vector<float> &output, const cv::Mat &bgr_image);
};
}

#endif
