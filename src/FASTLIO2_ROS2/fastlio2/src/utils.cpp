#include "utils.h"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <cmath>

// 禾赛点云转换函数
pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::hesai2FASTLIO(
    const sensor_msgs::msg::PointCloud2::SharedPtr& msg, 
    int filter_num, 
    double min_range, 
    double max_range
) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *input_cloud);

    pcl::PointCloud<pcl::PointXYZINormal>::Ptr output_cloud(new pcl::PointCloud<pcl::PointXYZINormal>);
    output_cloud->reserve(input_cloud->size() / filter_num + 1);

    // 修复符号对比警告
    for (size_t i = 0; i < input_cloud->size(); i += filter_num) {
        const auto& p = input_cloud->points[i];
        double range = sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
        if (range < min_range || range > max_range) continue;

        pcl::PointXYZINormal pt;
        pt.x = p.x;
        pt.y = p.y;
        pt.z = p.z;
        pt.intensity = p.intensity;
        pt.curvature = 0.0;
        output_cloud->push_back(pt);
    }
    return output_cloud;
}

// 修复getSec签名（添加const）
double Utils::getSec(const std_msgs::msg::Header& header) {
    return header.stamp.sec + header.stamp.nanosec / 1e9;
}

// 修复getTime返回值（rclcpp::Time）
rclcpp::Time Utils::getTime(double sec) {
    return rclcpp::Time(static_cast<int64_t>(sec * 1e9));
}

