/* 由模型输出构造统一的装甲板结果
 * 类别映射沿用同济自瞄的颜色、编号与尺寸语义
 */
#include "auto_aim/armor.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace auto_aim
{
/**
 * @brief 将模型颜色索引映射为同济颜色枚举
 *
 * @param color_id 模型颜色索引
 * @return Color 对应的颜色
 */
static Color ArmorColorFromIndex(int color_id)
{
    switch (color_id)
    {
        case 0:
            return blue;
        case 1:
            return red;
        case 2:
            return extinguish;
        default:
            return extinguish;
    }
}

/**
 * @brief 将模型编号索引映射为同济装甲板名称
 *
 * @param name_id 模型编号索引
 * @return ArmorName 对应的名称
 */
static ArmorName ArmorNameFromIndex(int name_id)
{
    switch (name_id)
    {
        case 0:
            return sentry;
        case 1:
            return one;
        case 2:
            return two;
        case 3:
            return three;
        case 4:
            return four;
        case 5:
            return five;
        case 6:
            return outpost;
        case 7:
            return base;
        default:
            return not_armor;
    }
}

/**
 * @brief 根据模型输出构造装甲板结果
 *
 * @param color_id 模型颜色索引
 * @param name_id 模型编号索引
 * @param confidence 检测置信度
 * @param box 外接矩形
 * @param armor_points 左上、左下、右下、右上四角点
 * @return 无返回值
 */
Armor::Armor(int color_id, int name_id, float confidence, const cv::Rect &box,
             std::vector<cv::Point2f> armor_points)
    : color(ArmorColorFromIndex(color_id)), center(0.0F, 0.0F), center_norm(0.0F, 0.0F),
      points(std::move(armor_points)), ratio(0.0), side_ratio(0.0), rectangular_error(0.0),
      type(name_id == 1 ? big : small), name(ArmorNameFromIndex(name_id)), priority(first),
      class_id(name_id), box(box), confidence(confidence), duplicated(false),
      xyz_in_gimbal(Eigen::Vector3d::Zero()), xyz_in_world(Eigen::Vector3d::Zero()),
      ypr_in_gimbal(Eigen::Vector3d::Zero()), ypr_in_world(Eigen::Vector3d::Zero()),
      ypd_in_world(Eigen::Vector3d::Zero()), yaw_raw(0.0)
{
    /* 汇总四角点，计算检测框几何属性 */
    center = (points[0] + points[1] + points[2] + points[3]) * 0.25F;
    const double left_width = cv::norm(points[0] - points[3]);
    const double right_width = cv::norm(points[1] - points[2]);
    const double top_length = cv::norm(points[0] - points[1]);
    const double bottom_length = cv::norm(points[3] - points[2]);
    const double max_width = std::max(left_width, right_width);
    const double max_length = std::max(top_length, bottom_length);
    ratio = max_width > 0.0 ? max_length / max_width : 0.0;

    /* 计算灯条边相对装甲板横向的垂直误差 */
    const cv::Point2f horizontal = ((points[1] + points[2]) - (points[0] + points[3])) * 0.5F;
    const double roll = std::atan2(horizontal.y, horizontal.x);
    const double left_angle = std::atan2(points[3].y - points[0].y, points[3].x - points[0].x);
    const double right_angle = std::atan2(points[2].y - points[1].y, points[2].x - points[1].x);
    rectangular_error = std::max(std::abs(left_angle - roll - CV_PI / 2.0),
                                 std::abs(right_angle - roll - CV_PI / 2.0));
}
}
