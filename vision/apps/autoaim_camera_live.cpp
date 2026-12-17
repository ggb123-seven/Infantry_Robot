/* 从海康相机或视频文件取图并执行 RKNN 装甲板检测
 * 数据流：相机取像线程发布帧 -> 调度循环入队 -> 十个 RKNN 上下文并行检测 -> 控制台与窗口；视频文件逐帧检测
 */
/* Includes --- */
#include "auto_aim/rknn_yolo.hpp"
#include "io/hik_camera.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

/* Private define --- */
namespace
{
/* RK3588S 三个 NPU 核共配十个 RKNN 上下文，用多上下文填满 NPU 与 CPU 预处理的间隙；队列约缓冲最近 80 ms 的帧 */
constexpr int kCameraWorkers = 10;                /* 相机模式工作线程数，单位：个 */
constexpr std::size_t kFrameQueueCapacity = 12U;  /* 相机帧队列容量，单位：帧 */
constexpr int kDisplayIntervalMs = 33;            /* 窗口最小刷新间隔，单位：ms */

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
 * @param argv 模型路径、运行时长、可选快照路径、视频输入和相机帧率参数
 * @return int 正常结束时返回零
 */
int main(int argc, char **argv)
{
    if (argc < 2 || argc > 8)
    {
        std::fprintf(stderr,
                     "用法: autoaim_camera_live <模型.rknn> [运行秒数=0] [结束快照.jpg|-] [--video 视频文件] "
                     "[--fps 相机帧率]\n");
        return 2;
    }

    /* 解析开关参数和位置参数，位置参数只保留运行时长与结束快照 */
    const char *video_path = nullptr;
    const char *fps_text = nullptr;
    std::vector<const char *> positional;
    for (int index = 2; index < argc; ++index)
    {
        if (std::string(argv[index]) == "--video" && index + 1 < argc)
        {
            video_path = argv[++index];
        }
        else if (std::string(argv[index]) == "--fps" && index + 1 < argc)
        {
            fps_text = argv[++index];
        }
        else if (std::string(argv[index]) == "-")
        {
            positional.push_back(argv[index]);
        }
        else if (argv[index][0] == '-')
        {
            std::fprintf(stderr, "未知参数 %s\n", argv[index]);
            return 2;
        }
        else
        {
            positional.push_back(argv[index]);
        }
    }
    if (positional.size() > 2U)
    {
        std::fprintf(stderr, "位置参数只能是运行时长和结束快照\n");
        return 2;
    }

    char *duration_end = nullptr;
    const bool has_duration = !positional.empty();
    const long parsed_seconds = has_duration ? std::strtol(positional[0], &duration_end, 10) : 0L;
    if (has_duration && (duration_end == positional[0] || *duration_end != '\0' || parsed_seconds < 0L ||
                      parsed_seconds > 86400L))
    {
        std::fprintf(stderr, "运行秒数必须是 0 到 86400 之间的整数\n");
        return 2;
    }
    const int run_seconds = static_cast<int>(parsed_seconds);
    const char *snapshot_path = positional.size() >= 2U && positional[1][0] != '-' ? positional[1] : nullptr;

    double camera_fps = 150.0;
    if (fps_text != nullptr)
    {
        char *fps_end = nullptr;
        camera_fps = std::strtod(fps_text, &fps_end);
        if (fps_end == fps_text || *fps_end != '\0' || !(camera_fps > 0.0) || camera_fps > 150.0)
        {
            std::fprintf(stderr, "相机帧率必须是大于零且不超过 150 的数值\n");
            return 2;
        }
    }
    const bool show_window = std::getenv("DISPLAY") != nullptr || std::getenv("WAYLAND_DISPLAY") != nullptr;
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    try
    {
        /* 按输入来源创建检测器：视频逐帧用一个，相机模式每个工作线程一个 */
        std::vector<std::unique_ptr<auto_aim::RknnYolo>> detectors;
        if (video_path != nullptr)
        {
            detectors.push_back(std::make_unique<auto_aim::RknnYolo>(argv[1]));
        }
        else
        {
            for (int index = 0; index < kCameraWorkers; ++index)
            {
                detectors.push_back(std::make_unique<auto_aim::RknnYolo>(argv[1]));
            }
        }

        /* 按参数连接相机或打开视频文件并创建窗口 */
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
            vision::HikCameraConfig camera_config;
            camera_config.frame_rate = camera_fps;
            camera = std::make_unique<vision::HikCamera>(camera_config);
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

        cv::Mat annotated;
        uint64_t processed = 0;
        uint64_t total_detections = 0;
        uint64_t source_frames = 0;

        if (video_path != nullptr)
        {
            /* 视频文件按原顺序逐帧检测，不受实时取帧覆盖影响 */
            auto_aim::RknnYolo &detector = *detectors[0];
            uint64_t last_seq = 0;
            auto last_report_time = std::chrono::steady_clock::now();
            auto next_report = last_report_time + std::chrono::seconds(1);
            uint64_t last_report_source_frames = 0;
            uint64_t last_report_processed = 0;
            const auto end_time = run_seconds > 0
                                      ? std::chrono::steady_clock::now() + std::chrono::seconds(run_seconds)
                                      : std::chrono::steady_clock::time_point::max();

            std::printf("视频检测已启动，%s\n", show_window ? "窗口内按 q 或 Esc 结束" : "按 Ctrl+C 结束");
            while (!stop_requested && std::chrono::steady_clock::now() < end_time)
            {
                cv::Mat image;
                /* 顺序读取视频帧，文件结束后退出检测 */
                if (!video.read(image))
                {
                    break;
                }
                last_seq++;

                double inference_ms = 0.0;
                const auto process_start = std::chrono::steady_clock::now();
                /* 将视频帧送入 RKNN 检测并绘制结果 */
                const std::vector<auto_aim::Armor> armors = detector.Detect(image, inference_ms);
                const auto process_stop = std::chrono::steady_clock::now();
                std::printf("TRACE source_seq=%llu inference=1 detections=%zu npu_ms=%.1f\n",
                            static_cast<unsigned long long>(last_seq), armors.size(), inference_ms);
                annotated = image.clone();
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
                    const uint64_t inferred_frames = processed - last_report_processed;
                    std::printf("统计 frame=%llu processed=%llu detections=%llu infer=%.1fms process=%.1fms "
                                "source_fps=%.1f inference_fps=%.1f skipped=%llu\n",
                                static_cast<unsigned long long>(last_seq),
                                static_cast<unsigned long long>(processed),
                                static_cast<unsigned long long>(total_detections), inference_ms, process_ms,
                                elapsed_s > 0.0
                                    ? static_cast<double>(last_seq - last_report_source_frames) / elapsed_s
                                    : 0.0,
                                elapsed_s > 0.0 ? static_cast<double>(inferred_frames) / elapsed_s : 0.0, 0ULL);
                    last_report_time = process_stop;
                    last_report_source_frames = last_seq;
                    last_report_processed = processed;
                    next_report = process_stop + std::chrono::seconds(1);
                }
            }
            source_frames = last_seq;
        }
        else
        {
            /* 相机模式：调度线程只负责取帧入队，十个工作线程并行推理 */
            std::mutex queue_mutex;
            std::condition_variable queue_cv;
            std::deque<vision::CameraFrame> frame_queue;
            bool workers_stop = false;

            std::mutex display_mutex;
            cv::Mat display_annotated;
            uint64_t display_seq = 0;

            std::atomic<uint64_t> processed_count{0U};
            std::atomic<uint64_t> detection_count{0U};
            std::atomic<uint64_t> dropped_queue_full{0U};
            std::atomic<uint64_t> missed_dispatch{0U};
            std::atomic<double> last_infer_ms{0.0};
            std::atomic<double> last_process_ms{0.0};
            std::mutex error_mutex;
            std::exception_ptr worker_error;

            /* 工作线程按帧号顺序取队列，各自持有独立 RKNN 上下文 */
            const auto Worker = [&](int index)
            {
                try
                {
                    while (true)
                    {
                        vision::CameraFrame job;
                        {
                            std::unique_lock<std::mutex> lock(queue_mutex);
                            queue_cv.wait(lock, [&]()
                            {
                                return workers_stop || !frame_queue.empty();
                            });
                            if (frame_queue.empty())
                            {
                                return;
                            }
                            job = std::move(frame_queue.front());
                            frame_queue.pop_front();
                        }

                        cv::Mat image(job.height, job.width, CV_8UC3, job.bgr.data());
                        double inference_ms = 0.0;
                        const auto process_start = std::chrono::steady_clock::now();
                        /* 对队列中的帧执行检测并记录实际送检帧号 */
                        const std::vector<auto_aim::Armor> armors = detectors[index]->Detect(image, inference_ms);
                        const auto process_stop = std::chrono::steady_clock::now();
                        last_infer_ms.store(inference_ms);
                        last_process_ms.store(
                            std::chrono::duration<double, std::milli>(process_stop - process_start).count());
                        std::printf("TRACE source_seq=%llu inference=1 detections=%zu npu_ms=%.1f\n",
                                    static_cast<unsigned long long>(job.seq), armors.size(), inference_ms);

                        /* 仅在需要显示或保存快照时生成标注帧，后台检测不做整帧克隆和绘制 */
                        if (show_window || snapshot_path != nullptr)
                        {
                            cv::Mat annotated_frame = image.clone();
                            DrawDetections(annotated_frame, armors);
                            {
                                std::lock_guard<std::mutex> lock(display_mutex);
                                if (job.seq >= display_seq)
                                {
                                    display_annotated = std::move(annotated_frame);
                                    display_seq = job.seq;
                                }
                            }
                        }
                        processed_count.fetch_add(1U);
                        detection_count.fetch_add(armors.size());

                        for (const auto &armor : armors)
                        {
                            /* 输出当前帧识别到的类别、位置和推理耗时 */
                            std::printf("frame=%llu %s %s confidence=%.3f center=(%.1f,%.1f) npu=%.1fms\n",
                                        static_cast<unsigned long long>(job.seq), ArmorColorText(armor.color),
                                        ArmorNameText(armor.name), armor.confidence, armor.center.x, armor.center.y,
                                        inference_ms);
                        }
                    }
                }
                catch (...)
                {
                    /* 记录首个工作线程异常并让调度循环尽快退出，由主线程统一报错 */
                    std::lock_guard<std::mutex> lock(error_mutex);
                    if (worker_error == nullptr)
                    {
                        worker_error = std::current_exception();
                    }
                    stop_requested = 1;
                }
            };

            std::vector<std::thread> workers;
            workers.reserve(kCameraWorkers);
            for (int index = 0; index < kCameraWorkers; ++index)
            {
                workers.emplace_back(Worker, index);
            }

            vision::CameraFrame frame;
            uint64_t last_seq = 0;
            uint64_t shown_seq = 0;
            auto last_report_time = std::chrono::steady_clock::now();
            auto next_report = last_report_time + std::chrono::seconds(1);
            auto next_display = last_report_time;
            uint64_t last_report_source_frames = 0;
            uint64_t last_report_processed = 0;
            const auto end_time = run_seconds > 0
                                      ? std::chrono::steady_clock::now() + std::chrono::seconds(run_seconds)
                                      : std::chrono::steady_clock::time_point::max();

            std::printf("相机检测已启动（%d 路并行，%.1f FPS），%s\n", kCameraWorkers, camera_fps,
                        show_window ? "窗口内按 q 或 Esc 结束" : "按 Ctrl+C 结束");
            while (!stop_requested && std::chrono::steady_clock::now() < end_time)
            {
                /* 提前结束不可恢复的相机卡死，避免后续停止操作阻塞 */
                ExitIfCameraFatal(*camera);

                /* 尽快取走最新帧并放入有界队列，队列满时丢最旧帧给新帧让路 */
                if (camera->GetLatestFrame(frame, last_seq))
                {
                    const uint64_t previous_seq = last_seq;
                    last_seq = frame.seq;
                    for (uint64_t skipped_seq = previous_seq + 1U; skipped_seq < frame.seq; ++skipped_seq)
                    {
                        missed_dispatch.fetch_add(1U);
                        std::printf("TRACE source_seq=%llu inference=0 reason=dispatch_missed\n",
                                    static_cast<unsigned long long>(skipped_seq));
                    }
                    {
                        std::lock_guard<std::mutex> lock(queue_mutex);
                        while (frame_queue.size() >= kFrameQueueCapacity)
                        {
                            const vision::CameraFrame dropped = std::move(frame_queue.front());
                            frame_queue.pop_front();
                            dropped_queue_full.fetch_add(1U);
                            std::printf("TRACE source_seq=%llu inference=0 reason=queue_full\n",
                                        static_cast<unsigned long long>(dropped.seq));
                        }
                        frame_queue.push_back(std::move(frame));
                    }
                    queue_cv.notify_one();
                }
                else
                {
                    /* 等待取像线程发布下一帧，200 us 轮询避免 1 ms 睡眠错过 150 FPS 的帧 */
                    std::this_thread::sleep_for(std::chrono::microseconds(200));
                }

                if (show_window)
                {
                    /* 按固定间隔刷新最新完成结果，避免窗口拖慢取帧入队 */
                    cv::Mat shown;
                    const auto display_now = std::chrono::steady_clock::now();
                    {
                        std::lock_guard<std::mutex> lock(display_mutex);
                        if (display_seq != shown_seq && display_now >= next_display)
                        {
                            shown = display_annotated.clone();
                            shown_seq = display_seq;
                        }
                    }
                    if (!shown.empty())
                    {
                        cv::imshow("Autoaim Camera Detection", shown);
                        next_display = display_now + std::chrono::milliseconds(kDisplayIntervalMs);
                    }
                    const int key = cv::waitKey(1) & 0xFF;
                    if (key == 'q' || key == 27)
                    {
                        stop_requested = 1;
                    }
                }

                const auto report_now = std::chrono::steady_clock::now();
                if (report_now >= next_report)
                {
                    /* 每秒输出采集帧率、实际送检帧率和未送检原因计数 */
                    const double elapsed_s = std::chrono::duration<double>(report_now - last_report_time).count();
                    const vision::CameraStats camera_stats = camera->GetStats();
                    const uint64_t processed_now = processed_count.load();
                    const uint64_t source_now = camera_stats.frames;
                    const uint64_t inferred_frames = processed_now - last_report_processed;
                    const uint64_t new_source_frames = source_now - last_report_source_frames;
                    const double source_fps = elapsed_s > 0.0 ? new_source_frames / elapsed_s : 0.0;
                    const double inference_fps = elapsed_s > 0.0 ? inferred_frames / elapsed_s : 0.0;
                    std::printf("统计 frame=%llu processed=%llu detections=%llu infer=%.1fms process=%.1fms "
                                "source_fps=%.1f inference_fps=%.1f skipped=%llu dropped=%llu missed=%llu\n",
                                static_cast<unsigned long long>(last_seq),
                                static_cast<unsigned long long>(processed_now),
                                static_cast<unsigned long long>(detection_count.load()), last_infer_ms.load(),
                                last_process_ms.load(), source_fps, inference_fps,
                                static_cast<unsigned long long>(last_seq - processed_now),
                                static_cast<unsigned long long>(dropped_queue_full.load()),
                                static_cast<unsigned long long>(missed_dispatch.load()));
                    last_report_time = report_now;
                    last_report_source_frames = source_now;
                    last_report_processed = processed_now;
                    next_report = report_now + std::chrono::seconds(1);
                }
            }

            /* 停止相机取像并等待队列中的帧检测完，再记录结束时尚未入队的采集帧 */
            ExitIfCameraFatal(*camera);
            camera->Stop();
            source_frames = camera->GetStats().frames;
            {
                std::lock_guard<std::mutex> lock(queue_mutex);
                workers_stop = true;
            }
            queue_cv.notify_all();
            for (std::thread &worker : workers)
            {
                worker.join();
            }
            if (worker_error != nullptr)
            {
                std::rethrow_exception(worker_error);
            }
            for (uint64_t skipped_seq = last_seq; skipped_seq < source_frames;)
            {
                ++skipped_seq;
                std::printf("TRACE source_seq=%llu inference=0 reason=shutdown_before_inference\n",
                            static_cast<unsigned long long>(skipped_seq));
            }
            processed = processed_count.load();
            total_detections = detection_count.load();
            {
                std::lock_guard<std::mutex> lock(display_mutex);
                annotated = display_annotated.clone();
            }
        }

        /* 结束窗口并保存最后一张带检测标注的图像 */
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
