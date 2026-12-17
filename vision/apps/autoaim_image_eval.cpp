/* 使用 RKNN 模型批量检测离线图片
 * 输出每张图片的检测信息和标注诊断图
 */
#include "auto_aim/rknn_yolo.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
/**
 * @brief 将装甲板名称转换为诊断输出文本
 *
 * @param name 装甲板名称
 * @return const char *名称文本
 */
const char *ArmorNameText(auto_aim::ArmorName name)
{
    switch (name)
    {
        case auto_aim::ArmorName::one:
            return "1";
        case auto_aim::ArmorName::two:
            return "2";
        case auto_aim::ArmorName::three:
            return "3";
        case auto_aim::ArmorName::four:
            return "4";
        case auto_aim::ArmorName::five:
            return "5";
        case auto_aim::ArmorName::sentry:
            return "sentry";
        case auto_aim::ArmorName::outpost:
            return "outpost";
        case auto_aim::ArmorName::base:
            return "base";
        default:
            return "not_armor";
    }
}

/**
 * @brief 将装甲板颜色转换为诊断输出文本
 *
 * @param color 装甲板颜色
 * @return const char *颜色文本
 */
const char *ArmorColorText(auto_aim::Color color)
{
    switch (color)
    {
        case auto_aim::Color::blue:
            return "blue";
        case auto_aim::Color::red:
            return "red";
        case auto_aim::Color::purple:
            return "purple";
        default:
            return "extinguish";
    }
}

/**
 * @brief 判断文件扩展名是否属于支持的图片格式
 *
 * @param path 待检查文件路径
 * @return bool 支持时返回 true
 */
bool IsImagePath(const std::filesystem::path &path)
{
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    return extension == ".jpg" || extension == ".jpeg" || extension == ".png" ||
           extension == ".bmp" || extension == ".tif" || extension == ".tiff";
}

/**
 * @brief 在图像上绘制装甲板角点、类别与置信度
 *
 * @param image 待标注图像
 * @param armors 装甲板检测结果
 * @return 无返回值
 */
void DrawDetections(cv::Mat &image, const std::vector<auto_aim::Armor> &armors)
{
    for (const auto &armor : armors)
    {
        std::vector<cv::Point> corners;
        corners.reserve(armor.points.size());
        for (const auto &point : armor.points)
        {
            corners.emplace_back(cvRound(point.x), cvRound(point.y));
        }
        cv::polylines(image, corners, true, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

        const std::string label = std::string(ArmorColorText(armor.color)) + " " +
                                  ArmorNameText(armor.name) + " " +
                                  cv::format("%.3f", armor.confidence);
        cv::putText(image, label, cv::Point(cvRound(armor.center.x), cvRound(armor.center.y)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    }
}
}

/**
 * @brief 对单张图片或目录批量执行离线装甲板检测
 *
 * @param argc 命令行参数数量
 * @param argv 命令行参数列表
 * @return int 全部图片处理成功时返回零
 */
int main(int argc, char **argv)
{
    if (argc != 4)
    {
        std::cerr << "用法: autoaim_image_eval <模型.rknn> <图片或目录> <诊断图目录>\n";
        return 2;
    }

    try
    {
        const std::filesystem::path input_path(argv[2]);
        const std::filesystem::path output_directory(argv[3]);
        std::vector<std::filesystem::path> image_paths;

        /* 收集单张图片或目录中的图片文件 */
        if (std::filesystem::is_regular_file(input_path))
        {
            image_paths.push_back(input_path);
        }
        else if (std::filesystem::is_directory(input_path))
        {
            for (const auto &entry : std::filesystem::directory_iterator(input_path))
            {
                if (entry.is_regular_file() && IsImagePath(entry.path()))
                {
                    image_paths.push_back(entry.path());
                }
            }
        }
        else
        {
            throw std::runtime_error("输入路径不是图片或目录");
        }

        if (image_paths.empty())
        {
            throw std::runtime_error("输入路径中没有可处理的图片");
        }
        std::sort(image_paths.begin(), image_paths.end());
        std::filesystem::create_directories(output_directory);

        /* 只加载一次模型，随后逐图完成推理与结果保存 */
        auto_aim::RknnYolo detector(argv[1]);
        size_t failed_images = 0U;
        for (const auto &image_path : image_paths)
        {
            cv::Mat image = cv::imread(image_path.string(), cv::IMREAD_COLOR);
            if (image.empty())
            {
                std::cerr << "无法读取图片 " << image_path << '\n';
                ++failed_images;
                continue;
            }

            double inference_ms = 0.0;
            const auto start = std::chrono::steady_clock::now();
            const std::vector<auto_aim::Armor> armors = detector.Detect(image, inference_ms);
            const auto stop = std::chrono::steady_clock::now();
            const double processing_ms = std::chrono::duration<double, std::milli>(stop - start).count();

            /* 保存标注图并打印类别、角点、置信度和耗时 */
            DrawDetections(image, armors);
            const std::filesystem::path output_path = output_directory /
                (image_path.stem().string() + "_det.jpg");
            if (!cv::imwrite(output_path.string(), image))
            {
                std::cerr << "无法保存诊断图 " << output_path << '\n';
                ++failed_images;
                continue;
            }

            std::cout << image_path.filename() << " detections=" << armors.size()
                      << " npu_ms=" << inference_ms << " processing_ms=" << processing_ms << '\n';
            for (const auto &armor : armors)
            {
                std::cout << "  " << ArmorColorText(armor.color) << ' ' << ArmorNameText(armor.name)
                          << " confidence=" << armor.confidence << " center=(" << armor.center.x << ','
                          << armor.center.y << ") points=";
                for (const auto &point : armor.points)
                {
                    std::cout << '(' << point.x << ',' << point.y << ')';
                }
                std::cout << '\n';
            }
            std::cout << "  output=" << output_path << '\n';
        }

        std::cout << "processed=" << image_paths.size() << " failed=" << failed_images << '\n';
        return failed_images == 0U ? 0 : 1;
    }
    catch (const std::exception &error)
    {
        std::cerr << "离线检测失败: " << error.what() << '\n';
        return 1;
    }
}
