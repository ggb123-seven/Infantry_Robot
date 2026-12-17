/* 从海康相机或视频文件逐帧取图并执行 RKNN 装甲板检测
 * 数据流：图像帧 -> RknnYolo 检测 -> 实时窗口、控制台结果与可选标注快照
 */
/* Includes --- */
#include "auto_aim/rknn_yolo.hpp"
#include "io/hik_camera.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <string>
#include <thread>
#include <vector>

/* Private function --- */
namespace
{
volatile std::sig_atomic_t stop_requested = 0;

/**
 * @brief 记录进程停止信号
 *
 * @param signal 信号编号
 * @return 无返回值
 */
void HandleSignal(int signal)
{
    (void)signal;
    stop_requested = 1;
}

/**
 * @brief 将装甲板编号转换为输出文本
 *
 * @param name 装甲板编号
 * @return const char *编号文本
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
 * @brief 将装甲板颜色转换为输出文本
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
 * @brief 在图像上绘制检测角点、类别和置信度
 *
 * @param image 待标注图像
 * @param armors 检测结果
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
                                  ArmorNameText(armor.name) + " " + cv::format("%.3f", armor.confidence);
        cv::putText(image, label, cv::Point(cvRound(armor.center.x), cvRound(armor.center.y)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    }

    const std::string status = armors.empty() ? "NO ARMOR DETECTED" : "DETECTED: " + std::to_string(armors.size());
    const cv::Scalar status_color = armors.empty() ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 0);
    cv::putText(image, status, cv::Point(24, 42), cv::FONT_HERSHEY_SIMPLEX, 1.0, status_color, 2, cv::LINE_AA);
}

/**
 * @brief 在取像线程不可恢复时结束进程
 *
 * @param camera 相机实例
 * @return 无返回值
 */
void ExitIfCameraFatal(vision::HikCamera &camera)
{
    if (camera.GetStats().fatal)
    {
        std::fprintf(stderr, "相机守护线程报告无法恢复的取像卡死\n");
        std::_Exit(3);
    }
}
}

/* Exported functions --- */
/**
 * @brief 从相机或视频流取图并执行装甲板检测
 *
 * @param argc 命令行参数数量
 * @param argv 模型路径、运行时长、可选快照路径和视频输入参数
 * @return int 正常结束时返回零
 */
int main(int argc, char **argv)
{
    if (argc < 2 || argc > 6)
    {
        std::fprintf(stderr, "用法: autoaim_camera_live <模型.rknn> [运行秒数=0] [结束快照.jpg|-] [--video 视频文件]\n");
        return 2;
    }

    const char *video_path = nullptr;
    int video_argument = -1;
    for (int index = 2; index < argc; ++index)
    {
        if (std::string(argv[index]) == "--video" && index + 1 < argc)
        {
            video_path = argv[index + 1];
            video_argument = index;
            break;
        }
    }

    char *duration_end = nullptr;
    const bool has_duration = argc >= 3 && std::string(argv[2]) != "--video";
    const long parsed_seconds = has_duration ? std::strtol(argv[2], &duration_end, 10) : 0L;
    if (has_duration && (duration_end == argv[2] || *duration_end != '\0' || parsed_seconds < 0L ||
                      parsed_seconds > 86400L))
    {
        std::fprintf(stderr, "运行秒数必须是 0 到 86400 之间的整数\n");
        return 2;
    }
    const int run_seconds = static_cast<int>(parsed_seconds);
    const char *snapshot_path = argc >= 4 && argv[3][0] != '-' && video_argument != 2 && video_argument != 3
                                    ? argv[3]
                                    : nullptr;
    const bool show_window = std::getenv("DISPLAY") != nullptr || std::getenv("WAYLAND_DISPLAY") != nullptr;
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    try
    {
        /* 加载推理模型并按参数连接相机或视频文件 */
        auto_aim::RknnYolo detector(argv[1]);
        std::unique_ptr<vision::HikCamera> camera;
        cv::VideoCapture video;
        if (video_path != nullptr)
        {
            if (!video.open(video_path))
            {
                throw std::runtime_error(std::string("无法打开视频文件 ") + video_path);
            }
        }
        else
        {
            camera = std::make_unique<vision::HikCamera>(vision::HikCameraConfig{});
            camera->Start();
        }
        if (show_window)
        {
            cv::namedWindow("Autoaim Camera Detection", cv::WINDOW_NORMAL);
        }
        else
        {
            std::printf("未检测到图形桌面环境，继续后台检测；在带 DISPLAY 或 WAYLAND_DISPLAY 的会话中运行可显示窗口\n");
        }

        vision::CameraFrame frame;
        cv::Mat annotated;
        uint64_t last_seq = 0;
        uint64_t processed = 0;
        uint64_t total_detections = 0;
        auto last_report_time = std::chrono::steady_clock::now();
        auto next_report = last_report_time + std::chrono::seconds(1);
        uint64_t last_report_source_frames = 0;
        uint64_t last_report_processed = 0;
        const auto end_time = run_seconds > 0
                                  ? std::chrono::steady_clock::now() + std::chrono::seconds(run_seconds)
                                  : std::chrono::steady_clock::time_point::max();

        std::printf("%s检测已启动，%s\n", video_path != nullptr ? "视频" : "相机",
                    show_window ? "窗口内按 q 或 Esc 结束" : "按 Ctrl+C 结束");
        while (!stop_requested && std::chrono::steady_clock::now() < end_time)
        {
            cv::Mat image;
            if (video_path != nullptr)
            {
                /* 顺序读取视频帧，文件结束后退出检测 */
                if (!video.read(image))
                {
                    break;
                }
                last_seq++;
            }
            else
            {
                /* 提前结束不可恢复的相机卡死，避免后续停止操作阻塞 */
                ExitIfCameraFatal(*camera);

                /* 获取相机线程发布的最新帧 */
                if (!camera->GetLatestFrame(frame, last_seq))
                {
                    /* 等待取像线程发布下一帧，避免忙等占用处理器 */
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                const uint64_t previous_seq = last_seq;
                last_seq = frame.seq;
                for (uint64_t skipped_seq = previous_seq + 1; skipped_seq < frame.seq; ++skipped_seq)
                {
                    std::printf("TRACE source_seq=%llu inference=0 reason=latest_frame_overwritten\n",
                                static_cast<unsigned long long>(skipped_seq));
                }
                image = cv::Mat(frame.height, frame.width, CV_8UC3, frame.bgr.data());
            }

            double inference_ms = 0.0;
            const auto process_start = std::chrono::steady_clock::now();
            /* 将最新 BGR 帧送入 RKNN 检测并绘制结果 */
            const std::vector<auto_aim::Armor> armors = detector.Detect(image, inference_ms);
            const auto process_stop = std::chrono::steady_clock::now();
            std::printf("TRACE source_seq=%llu inference=1 detections=%zu npu_ms=%.1f\n",
                        static_cast<unsigned long long>(last_seq), armors.size(), inference_ms);
            annotated = image.clone();
            /* 绘制目标轮廓并累计本次处理结果 */
            DrawDetections(annotated, armors);
            if (show_window)
            {
                cv::imshow("Autoaim Camera Detection", annotated);
                const int key = cv::waitKey(1) & 0xFF;
                if (key == 'q' || key == 27)
                {
                    stop_requested = 1;
                }
            }
            processed++;
            total_detections += armors.size();

            for (const auto &armor : armors)
            {
                /* 输出当前帧识别到的类别、位置和推理耗时 */
                std::printf("frame=%llu %s %s confidence=%.3f center=(%.1f,%.1f) npu=%.1fms\n",
                            static_cast<unsigned long long>(last_seq), ArmorColorText(armor.color),
                            ArmorNameText(armor.name), armor.confidence, armor.center.x, armor.center.y,
                            inference_ms);
            }

            if (process_stop >= next_report)
            {
                const double elapsed_s = std::chrono::duration<double>(process_stop - last_report_time).count();
                const double process_ms = std::chrono::duration<double, std::milli>(process_stop - process_start)
                                              .count();
                uint64_t source_frames = last_seq - last_report_source_frames;
                if (camera != nullptr)
                {
                    const vision::CameraStats camera_stats = camera->GetStats();
                    source_frames = camera_stats.frames - last_report_source_frames;
                    last_report_source_frames = camera_stats.frames;
                }
                const uint64_t inferred_frames = processed - last_report_processed;
                std::printf("统计 frame=%llu processed=%llu detections=%llu infer=%.1fms process=%.1fms "
                            "source_fps=%.1f inference_fps=%.1f skipped=%llu\n",
                            static_cast<unsigned long long>(last_seq), static_cast<unsigned long long>(processed),
                            static_cast<unsigned long long>(total_detections), inference_ms, process_ms,
                            elapsed_s > 0.0 ? static_cast<double>(source_frames) / elapsed_s : 0.0,
                            elapsed_s > 0.0 ? static_cast<double>(inferred_frames) / elapsed_s : 0.0,
                            static_cast<unsigned long long>(video_path != nullptr ? 0U : last_seq - processed));
                last_report_time = process_stop;
                if (camera == nullptr)
                {
                    last_report_source_frames = last_seq;
                }
                last_report_processed = processed;
                next_report = process_stop + std::chrono::seconds(1);
            }
        }

        /* 停止相机取像并保存最后一张带检测标注的图像 */
        uint64_t source_frames = last_seq;
        if (camera != nullptr)
        {
            /* 防止停止过程等待已卡死的 SDK 线程 */
            ExitIfCameraFatal(*camera);
            camera->Stop();
            source_frames = camera->GetStats().frames;
            /* 标记结束前采集但未轮到推理的帧 */
            for (uint64_t skipped_seq = last_seq; skipped_seq < source_frames;)
            {
                ++skipped_seq;
                std::printf("TRACE source_seq=%llu inference=0 reason=shutdown_before_inference\n",
                            static_cast<unsigned long long>(skipped_seq));
            }
        }
        if (show_window)
        {
            cv::destroyWindow("Autoaim Camera Detection");
        }
        if (snapshot_path != nullptr && annotated.empty())
        {
            std::fprintf(stderr, "运行期间没有取得可保存的图像\n");
            return 1;
        }
        if (snapshot_path != nullptr && !cv::imwrite(snapshot_path, annotated))
        {
            std::fprintf(stderr, "无法保存结束快照 %s\n", snapshot_path);
            return 1;
        }
        std::printf("结束 processed=%llu detections=%llu source_frames=%llu snapshot=%s\n",
                    static_cast<unsigned long long>(processed),
                    static_cast<unsigned long long>(total_detections),
                    static_cast<unsigned long long>(source_frames),
                    snapshot_path != nullptr ? snapshot_path : "未保存");
        return 0;
    }
    catch (const std::exception &error)
    {
        std::fprintf(stderr, "实时检测失败: %s\n", error.what());
        return 1;
    }
}
