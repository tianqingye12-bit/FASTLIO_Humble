#pragma once
#include <iomanip>
#include <iostream>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <std_msgs/msg/header.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
//#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <pcl_conversions/pcl_conversions.h>

#define RESET "\033[0m"
#define BLACK "\033[30m"  /* Black */
#define RED "\033[31m"    /* Red */
#define GREEN "\033[32m"  /* Green */
#define YELLOW "\033[33m" /* Yellow */
#define BLUE "\033[34m"   /* Blue */
#define PURPLE "\033[35m" /* Purple */
#define CYAN "\033[36m"   /* Cyan */
#define WHITE "\033[37m"  /* White */

class Utils
{
public:
    // 原有livox2PCL声明（保留）
   // static pcl::PointCloud<pcl::PointXYZINormal>::Ptr livox2PCL(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg, int filter_num, double min_range, double max_range);
    
    // 新增：禾赛转换函数声明（核心修复：归属到Utils类，参数类型写全）
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr hesai2FASTLIO(
        const sensor_msgs::msg::PointCloud2::SharedPtr& msg, 
        int filter_num, 
        double min_range, 
        double max_range
    );

    // 原有getSec/getTime等函数（保留）
    static double getSec(const std_msgs::msg::Header& header);
    static rclcpp::Time getTime(double sec);
};


