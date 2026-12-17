/* 装甲板检测结果类型沿用同济自瞄接口
 * 图像检测结果通过 Armor 传递角点、类别和置信度
 */
#ifndef AUTO_AIM_ARMOR_HPP
#define AUTO_AIM_ARMOR_HPP

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include <cstddef>
#include <vector>

namespace auto_aim
{
enum Color
{
    red,          /* 红色 */
    blue,         /* 蓝色 */
    extinguish,   /* 灰色 */
    purple        /* 紫色 */
};

enum ArmorType
{
    big,          /* 大装甲板 */
    small         /* 小装甲板 */
};

enum ArmorName
{
    one,          /* 一号 */
    two,          /* 二号 */
    three,        /* 三号 */
    four,         /* 四号 */
    five,         /* 五号 */
    sentry,       /* 哨兵 */
    outpost,      /* 前哨站 */
    base,         /* 基地 */
    not_armor     /* 非装甲板 */
};

enum ArmorPriority
{
    first = 1,    /* 第一优先级 */
    second,       /* 第二优先级 */
    third,        /* 第三优先级 */
    forth,        /* 第四优先级 */
    fifth         /* 第五优先级 */
};

struct Lightbar
{
    std::size_t id = 0U;                  /* 灯条序号 */
    Color color = extinguish;             /* 灯条颜色 */
    cv::Point2f center{};                 /* 中心坐标，单位：像素 */
    cv::Point2f top{};                    /* 顶端坐标，单位：像素 */
    cv::Point2f bottom{};                 /* 底端坐标，单位：像素 */
    cv::Point2f top2bottom{};             /* 顶底向量，单位：像素 */
    std::vector<cv::Point2f> points;      /* 灯条特征点，单位：像素 */
    double angle = 0.0;                   /* 灯条角度，单位：rad */
    double angle_error = 0.0;             /* 垂直角误差，单位：rad */
    double length = 0.0;                  /* 灯条长度，单位：像素 */
    double width = 0.0;                   /* 灯条宽度，单位：像素 */
    double ratio = 0.0;                   /* 长宽比 */
    cv::RotatedRect rotated_rect{};       /* 旋转矩形 */
};

struct Armor
{
    Color color;                              /* 装甲板颜色 */
    Lightbar left;                            /* 左灯条 */
    Lightbar right;                           /* 右灯条 */
    cv::Point2f center;                       /* 中心坐标，单位：像素 */
    cv::Point2f center_norm;                  /* 归一化中心坐标 */
    std::vector<cv::Point2f> points;          /* 四角点，单位：像素 */
    double ratio;                             /* 装甲板长宽比 */
    double side_ratio;                        /* 灯条长度比 */
    double rectangular_error;                 /* 矩形误差，单位：rad */
    ArmorType type;                           /* 装甲板类型 */
    ArmorName name;                           /* 装甲板编号 */
    ArmorPriority priority;                   /* 目标优先级 */
    int class_id;                             /* 模型类别编号 */
    cv::Rect box;                             /* 外接矩形，单位：像素 */
    cv::Mat pattern;                          /* 装甲板图案 */
    double confidence;                        /* 目标置信度 */
    bool duplicated;                          /* 重复目标标志 */
    Eigen::Vector3d xyz_in_gimbal;            /* 云台坐标位置，单位：m */
    Eigen::Vector3d xyz_in_world;             /* 世界坐标位置，单位：m */
    Eigen::Vector3d ypr_in_gimbal;            /* 云台坐标姿态，单位：rad */
    Eigen::Vector3d ypr_in_world;             /* 世界坐标姿态，单位：rad */
    Eigen::Vector3d ypd_in_world;             /* 世界坐标球坐标 */
    double yaw_raw;                           /* 原始偏航角，单位：rad */

    /**
     * @brief 根据模型输出初始化装甲板检测结果
     *
     * @param color_id 颜色类别索引
     * @param name_id 编号类别索引
     * @param confidence 检测置信度
     * @param box 外接矩形
     * @param armor_points 按左上、左下、右下、右上排列的四角点
     * @return 无返回值
     */
    Armor(int color_id, int name_id, float confidence, const cv::Rect &box,
          std::vector<cv::Point2f> armor_points);
};
}

#endif
