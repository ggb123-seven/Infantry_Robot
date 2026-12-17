/* 在 RK3588 NPU 上执行装甲板检测
 * 输入为 BGR 图像，输出为原图坐标系下的 Armor 列表
 */
#include "auto_aim/rknn_yolo.hpp"

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <utility>

namespace auto_aim
{
namespace
{
constexpr int kInputSide = 640;
constexpr float kScoreThreshold = 0.7F;
constexpr float kNmsThreshold = 0.3F;
constexpr float kMinimumConfidence = 0.8F;

/**
 * @brief 构造带有 RKNN 状态码的异常
 *
 * @param operation 失败的操作
 * @param status RKNN 状态码
 * @return std::runtime_error 操作失败信息
 */
std::runtime_error RknnFailure(const std::string &operation, int status)
{
    return std::runtime_error(operation + " 失败，RKNN 状态码 " + std::to_string(status));
}

/**
 * @brief 将模型置信度变换到零至一范围
 *
 * @param value 模型置信度对数值
 * @return float 变换后的置信度
 */
float Sigmoid(float value)
{
    const float clipped = std::clamp(value, -80.0F, 80.0F);
    return 1.0F / (1.0F + std::exp(-clipped));
}

/**
 * @brief 按同济自瞄规则检查装甲板尺寸和编号组合
 *
 * @param armor 装甲板检测结果
 * @return bool 组合有效时返回 true
 */
bool ArmorTypeMatches(const Armor &armor)
{
    if (armor.type == ArmorType::small)
    {
        return armor.name != ArmorName::one && armor.name != ArmorName::base;
    }

    return armor.name != ArmorName::two && armor.name != ArmorName::sentry &&
           armor.name != ArmorName::outpost;
}
}

/**
 * @brief 从指定文件加载 RKNN 模型
 *
 * @param model_path RKNN 模型文件路径
 * @return 无返回值
 */
RknnYolo::RknnYolo(const std::string &model_path)
{
    /* 读取模型文件并创建 RKNN 上下文 */
    std::ifstream model_file(model_path, std::ios::binary | std::ios::ate);
    if (!model_file)
    {
        throw std::runtime_error("无法打开模型文件 " + model_path);
    }

    const std::streamsize model_size = model_file.tellg();
    if (model_size <= 0)
    {
        throw std::runtime_error("模型文件为空或无法读取长度 " + model_path);
    }

    model_data_.resize(static_cast<size_t>(model_size));
    model_file.seekg(0, std::ios::beg);
    model_file.read(reinterpret_cast<char *>(model_data_.data()), model_size);
    if (!model_file)
    {
        throw std::runtime_error("模型文件读取不完整 " + model_path);
    }

    int status = rknn_init(&context_, model_data_.data(), model_data_.size(), 0, nullptr);
    if (status != RKNN_SUCC)
    {
        throw RknnFailure("rknn_init", status);
    }
    initialized_ = true;

    /* 核对模型输入和输出形状 */
    try
    {
        rknn_input_output_num io_count{};
        status = rknn_query(context_, RKNN_QUERY_IN_OUT_NUM, &io_count, sizeof(io_count));
        if (status != RKNN_SUCC)
        {
            throw RknnFailure("查询模型输入输出数量", status);
        }
        if (io_count.n_input != 1U || io_count.n_output != 1U)
        {
            throw std::runtime_error("模型必须包含一个输入和一个输出");
        }

        rknn_tensor_attr input_attr{};
        input_attr.index = 0U;
        status = rknn_query(context_, RKNN_QUERY_INPUT_ATTR, &input_attr, sizeof(input_attr));
        if (status != RKNN_SUCC)
        {
            throw RknnFailure("查询模型输入属性", status);
        }
        if (input_attr.n_elems != kInputElements)
        {
            throw std::runtime_error("模型输入元素数与 640×640 RGB 约定不一致");
        }

        rknn_tensor_attr output_attr{};
        output_attr.index = 0U;
        status = rknn_query(context_, RKNN_QUERY_OUTPUT_ATTR, &output_attr, sizeof(output_attr));
        if (status != RKNN_SUCC)
        {
            throw RknnFailure("查询模型输出属性", status);
        }
        if (output_attr.n_dims != 3U || output_attr.dims[0] != 1U ||
            output_attr.dims[1] != kCandidateCount || output_attr.dims[2] != kFeatureCount ||
            output_attr.n_elems != kCandidateCount * kFeatureCount)
        {
            throw std::runtime_error("模型输出形状与 [1,25200,22] 约定不一致");
        }
    }
    catch (...)
    {
        rknn_destroy(context_);
        context_ = 0;
        initialized_ = false;
        throw;
    }
}

/**
 * @brief 释放 RKNN 推理上下文
 *
 * @return 无返回值
 */
RknnYolo::~RknnYolo()
{
    if (initialized_)
    {
        rknn_destroy(context_);
    }
}

/**
 * @brief 检测图像中的装甲板
 *
 * @param bgr_image 输入 BGR 图像
 * @param inference_ms NPU 单次推理耗时，单位：ms
 * @return std::vector<Armor> 原图坐标系下的检测结果
 */
std::vector<Armor> RknnYolo::Detect(const cv::Mat &bgr_image, double &inference_ms)
{
    const double scale = std::min(static_cast<double>(kInputSide) / bgr_image.rows,
                                  static_cast<double>(kInputSide) / bgr_image.cols);
    const int resized_width = static_cast<int>(bgr_image.cols * scale);
    const int resized_height = static_cast<int>(bgr_image.rows * scale);
    cv::Mat canvas = cv::Mat::zeros(kInputSide, kInputSide, CV_8UC3);

    /* 左上对齐缩放图像，剩余区域补黑并转换为 RGB */
    cv::Mat resized = canvas(cv::Rect(0, 0, resized_width, resized_height));
    cv::resize(bgr_image, resized, resized.size(), 0.0, 0.0, cv::INTER_LINEAR);
    cv::Mat rgb_image;
    cv::cvtColor(canvas, rgb_image, cv::COLOR_BGR2RGB);

    /* 执行 NPU 推理并解码模型输出 */
    const std::vector<float> output = Infer(rgb_image, inference_ms);
    return Decode(output, bgr_image);
}

/**
 * @brief 执行图像预处理和 RKNN 推理
 *
 * @param rgb_image 输入 RGB 图像
 * @param inference_ms NPU 单次推理耗时，单位：ms
 * @return std::vector<float> 模型输出张量
 */
std::vector<float> RknnYolo::Infer(const cv::Mat &rgb_image, double &inference_ms)
{
    rknn_input input{};
    input.index = 0U;
    input.buf = const_cast<uint8_t *>(rgb_image.data);
    input.size = static_cast<uint32_t>(rgb_image.total() * rgb_image.elemSize());
    input.pass_through = 0U;
    input.type = RKNN_TENSOR_UINT8;
    input.fmt = RKNN_TENSOR_NHWC;

    int status = rknn_inputs_set(context_, 1U, &input);
    if (status != RKNN_SUCC)
    {
        throw RknnFailure("设置模型输入", status);
    }

    const auto start = std::chrono::steady_clock::now();
    status = rknn_run(context_, nullptr);
    const auto stop = std::chrono::steady_clock::now();
    if (status != RKNN_SUCC)
    {
        throw RknnFailure("执行模型推理", status);
    }
    inference_ms = std::chrono::duration<double, std::milli>(stop - start).count();

    rknn_output rknn_result{};
    rknn_result.index = 0U;
    rknn_result.want_float = 1U;
    status = rknn_outputs_get(context_, 1U, &rknn_result, nullptr);
    if (status != RKNN_SUCC)
    {
        throw RknnFailure("读取模型输出", status);
    }

    const uint32_t expected_bytes = kCandidateCount * kFeatureCount * sizeof(float);
    if (rknn_result.size < expected_bytes)
    {
        rknn_outputs_release(context_, 1U, &rknn_result);
        throw std::runtime_error("模型输出字节数不足");
    }

    const float *output_data = static_cast<const float *>(rknn_result.buf);
    std::vector<float> output;
    try
    {
        output.assign(output_data, output_data + kCandidateCount * kFeatureCount);
    }
    catch (...)
    {
        rknn_outputs_release(context_, 1U, &rknn_result);
        throw;
    }
    rknn_outputs_release(context_, 1U, &rknn_result);
    return output;
}

/**
 * @brief 解码模型输出并筛选装甲板
 *
 * @param output 模型输出张量
 * @param bgr_image 输入 BGR 图像
 * @return std::vector<Armor> 原图坐标系下的检测结果
 */
std::vector<Armor> RknnYolo::Decode(const std::vector<float> &output, const cv::Mat &bgr_image)
{
    const double scale = std::min(static_cast<double>(kInputSide) / bgr_image.rows,
                                  static_cast<double>(kInputSide) / bgr_image.cols);
    std::vector<int> color_ids;
    std::vector<int> name_ids;
    std::vector<float> confidences;
    std::vector<cv::Rect> boxes;
    std::vector<std::vector<cv::Point2f>> armor_points;

    /* 按模型输出置信度筛选候选框并还原四角点 */
    for (uint32_t row_index = 0U; row_index < kCandidateCount; ++row_index)
    {
        const float *row = output.data() + row_index * kFeatureCount;
        if (!std::all_of(row, row + kFeatureCount, [](float value) { return std::isfinite(value); }))
        {
            continue;
        }

        const float confidence = Sigmoid(row[8]);
        if (confidence < kScoreThreshold)
        {
            continue;
        }

        const int color_id = static_cast<int>(std::max_element(row + 9, row + 13) - (row + 9));
        const int name_id = static_cast<int>(std::max_element(row + 13, row + 22) - (row + 13));
        std::vector<cv::Point2f> points{
            {static_cast<float>(row[0] / scale), static_cast<float>(row[1] / scale)},
            {static_cast<float>(row[6] / scale), static_cast<float>(row[7] / scale)},
            {static_cast<float>(row[4] / scale), static_cast<float>(row[5] / scale)},
            {static_cast<float>(row[2] / scale), static_cast<float>(row[3] / scale)}};

        const float min_x = std::min({points[0].x, points[1].x, points[2].x, points[3].x});
        const float max_x = std::max({points[0].x, points[1].x, points[2].x, points[3].x});
        const float min_y = std::min({points[0].y, points[1].y, points[2].y, points[3].y});
        const float max_y = std::max({points[0].y, points[1].y, points[2].y, points[3].y});
        const cv::Rect box(static_cast<int>(min_x), static_cast<int>(min_y),
                           static_cast<int>(max_x - min_x), static_cast<int>(max_y - min_y));
        if (box.width <= 0 || box.height <= 0)
        {
            continue;
        }

        color_ids.push_back(color_id);
        name_ids.push_back(name_id);
        confidences.push_back(confidence);
        boxes.push_back(box);
        armor_points.push_back(std::move(points));
    }

    /* 执行 NMS 并应用同济自瞄的名称、置信度和尺寸过滤 */
    std::vector<int> kept_indices;
    cv::dnn::NMSBoxes(boxes, confidences, kScoreThreshold, kNmsThreshold, kept_indices);
    std::vector<Armor> armors;
    for (int index : kept_indices)
    {
        Armor armor(color_ids[index], name_ids[index], confidences[index], boxes[index],
                    std::move(armor_points[index]));
        if (armor.name == ArmorName::not_armor || armor.confidence <= kMinimumConfidence ||
            !ArmorTypeMatches(armor))
        {
            continue;
        }

        armor.center_norm.x = armor.center.x / bgr_image.cols;
        armor.center_norm.y = armor.center.y / bgr_image.rows;
        armors.push_back(std::move(armor));
    }

    return armors;
}
}
