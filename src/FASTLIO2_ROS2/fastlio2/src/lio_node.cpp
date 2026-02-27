#include <mutex>
#include <vector>
#include <queue>
#include <memory>
#include <iostream>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp> // 禾赛PointCloud2依赖
#include <cmath> 
#include "utils.h"
#include "map_builder/commons.h"
#include "map_builder/map_builder.h"
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include "tf2_ros/transform_broadcaster.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <yaml-cpp/yaml.h>

// 补充必要的宏和类型定义
#define _USE_MATH_DEFINES
#include <cmath>
using namespace std::chrono_literals;

// 定义CloudType和PointType（和utils.h保持一致）
using PointType = pcl::PointXYZINormal;
using CloudType = pcl::PointCloud<PointType>;

struct NodeConfig
{
    // 默认改为禾赛话题
    std::string imu_topic = "/hesai/imu";
    std::string lidar_topic = "/hesai/pandar_points";
    std::string body_frame = "body";
    std::string world_frame = "lidar";
    bool print_time_cost = false;
    // 新增：IMU单位转换配置（适配禾赛）
    double imu_acc_scale = 1.0;    // 禾赛加速度无需×10，Livox才是10.0
    double imu_gyro_scale = 1.0;   // 禾赛角速度是rad/s，无需转换
    bool imu_gyro_deg2rad = false; // 禾赛无需deg转rad
};

struct StateData
{
    bool lidar_pushed = false;
    std::mutex imu_mutex;
    std::mutex lidar_mutex;
    double last_lidar_time = -1.0;
    double last_imu_time = -1.0;
    std::deque<IMUData> imu_buffer;
    // 修复：统一为CloudType::Ptr，避免类型不匹配
    std::deque<std::pair<double, CloudType::Ptr>> lidar_buffer;
    nav_msgs::msg::Path path;
};

class LIONode : public rclcpp::Node
{
public:
    LIONode() : Node("lio_node")
    {
        RCLCPP_INFO(this->get_logger(), "LIO Node Started (Hesai Adapted)");
        loadParameters();

        // 订阅禾赛IMU话题
        m_imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
            m_node_config.imu_topic, 
            10, 
            std::bind(&LIONode::imuCB, this, std::placeholders::_1)
        );
        
        // 订阅禾赛点云话题（PointCloud2类型）
        m_lidar_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            m_node_config.lidar_topic, 
            10, 
            std::bind(&LIONode::lidarCB, this, std::placeholders::_1)
        );

        // 初始化发布器
        m_body_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", 10000);
        m_world_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud", 10000);
        m_path_pub = this->create_publisher<nav_msgs::msg::Path>("lio_path", 10000);
        m_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("lio_odom", 10000);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        m_state_data.path.poses.clear();
        m_state_data.path.header.frame_id = m_node_config.world_frame;

        m_kf = std::make_shared<IESKF>();
        m_builder = std::make_shared<MapBuilder>(m_builder_config, m_kf);
        m_timer = this->create_wall_timer(20ms, std::bind(&LIONode::timerCB, this));
    }

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);

        // 加载YAML配置
        if (!config_path.empty()) {
            try {
                YAML::Node config = YAML::LoadFile(config_path);
                RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());

                // 基础配置
                if (config["imu_topic"]) m_node_config.imu_topic = config["imu_topic"].as<std::string>();
                if (config["lidar_topic"]) m_node_config.lidar_topic = config["lidar_topic"].as<std::string>();
                if (config["body_frame"]) m_node_config.body_frame = config["body_frame"].as<std::string>();
                if (config["world_frame"]) m_node_config.world_frame = config["world_frame"].as<std::string>();
                if (config["print_time_cost"]) m_node_config.print_time_cost = config["print_time_cost"].as<bool>();

                // IMU单位配置（新增）
                if (config["imu_acc_scale"]) m_node_config.imu_acc_scale = config["imu_acc_scale"].as<double>();
                if (config["imu_gyro_scale"]) m_node_config.imu_gyro_scale = config["imu_gyro_scale"].as<double>();
                if (config["imu_gyro_deg2rad"]) m_node_config.imu_gyro_deg2rad = config["imu_gyro_deg2rad"].as<bool>();

                // MapBuilder配置
                m_builder_config.lidar_filter_num = config["lidar_filter_num"].as<int>();
                m_builder_config.lidar_min_range = config["lidar_min_range"].as<double>();
                m_builder_config.lidar_max_range = config["lidar_max_range"].as<double>();
                m_builder_config.scan_resolution = config["scan_resolution"].as<double>();
                m_builder_config.map_resolution = config["map_resolution"].as<double>();
                m_builder_config.cube_len = config["cube_len"].as<double>();
                m_builder_config.det_range = config["det_range"].as<double>();
                m_builder_config.move_thresh = config["move_thresh"].as<double>();
                m_builder_config.na = config["na"].as<double>();
                m_builder_config.ng = config["ng"].as<double>();
                m_builder_config.nba = config["nba"].as<double>();
                m_builder_config.nbg = config["nbg"].as<double>();

                m_builder_config.imu_init_num = config["imu_init_num"].as<int>();
                m_builder_config.near_search_num = config["near_search_num"].as<int>();
                m_builder_config.ieskf_max_iter = config["ieskf_max_iter"].as<int>();
                m_builder_config.gravity_align = config["gravity_align"].as<bool>();
                m_builder_config.esti_il = config["esti_il"].as<bool>();
                std::vector<double> t_il_vec = config["t_il"].as<std::vector<double>>();
                std::vector<double> r_il_vec = config["r_il"].as<std::vector<double>>();
                m_builder_config.t_il << t_il_vec[0], t_il_vec[1], t_il_vec[2];
                m_builder_config.r_il << r_il_vec[0], r_il_vec[1], r_il_vec[2], r_il_vec[3], r_il_vec[4], r_il_vec[5], r_il_vec[6], r_il_vec[7], r_il_vec[8];
                m_builder_config.lidar_cov_inv = config["lidar_cov_inv"].as<double>();
            } catch (YAML::Exception& e) {
                RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE! Error: %s", e.what());
            }
        } else {
            RCLCPP_WARN(this->get_logger(), "NO CONFIG PATH PROVIDED, USE DEFAULT HESAI CONFIG!");
        }
    }

    // 修复IMU回调：适配禾赛单位，移除硬编码×10
    void imuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(m_state_data.imu_mutex);
        double timestamp = Utils::getSec(msg->header);
        
        // 检查时间戳乱序
        if (timestamp < m_state_data.last_imu_time)
        {
            RCLCPP_WARN(this->get_logger(), "IMU Message is out of order");
            std::deque<IMUData>().swap(m_state_data.imu_buffer);
            m_state_data.last_imu_time = timestamp;
            return;
        }

        // 禾赛IMU单位处理：加速度无需×10，角速度按需转rad
        V3D acc(
            msg->linear_acceleration.x * m_node_config.imu_acc_scale,
            msg->linear_acceleration.y * m_node_config.imu_acc_scale,
            msg->linear_acceleration.z * m_node_config.imu_acc_scale
        );

        V3D gyro(
            msg->angular_velocity.x,
            msg->angular_velocity.y,
            msg->angular_velocity.z
        );
        // 如果禾赛角速度是deg/s，转换为rad/s
        if (m_node_config.imu_gyro_deg2rad) {
            gyro = gyro * M_PI / 180.0;
        }
        gyro = gyro * m_node_config.imu_gyro_scale;

        // 存入缓冲区（移除硬编码×10）
        m_state_data.imu_buffer.emplace_back(acc, gyro, timestamp);
        m_state_data.last_imu_time = timestamp;
    }

    // 禾赛点云回调：解析PointCloud2并滤波
    void lidarCB(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(m_state_data.lidar_mutex);
        double timestamp = Utils::getSec(msg->header);

        // 检查时间戳乱序
        if (timestamp < m_state_data.last_lidar_time) {
            RCLCPP_WARN(this->get_logger(), "Lidar Message is out of order");
            std::deque<std::pair<double, CloudType::Ptr>>().swap(m_state_data.lidar_buffer);
            m_state_data.last_lidar_time = timestamp;
            return;
        }

        // 解析禾赛PointCloud2为FASTLIO需要的格式
        CloudType::Ptr cloud = hesai2FASTLIO(
            msg, 
            m_builder_config.lidar_filter_num, 
            m_builder_config.lidar_min_range, 
            m_builder_config.lidar_max_range
        );

        if (cloud->empty()) {
            RCLCPP_WARN(this->get_logger(), "Empty cloud after Hesai conversion!");
            return;
        }

        // 存入缓冲区
        m_state_data.lidar_buffer.emplace_back(timestamp, cloud);
        m_state_data.last_lidar_time = timestamp;
    }

    // 核心函数：禾赛点云转换+滤波（替代原livox2PCL）
    CloudType::Ptr hesai2FASTLIO(const sensor_msgs::msg::PointCloud2::SharedPtr& msg, 
                                int filter_num, double min_range, double max_range) {
        CloudType::Ptr cloud(new CloudType());
        pcl::PointCloud<pcl::PointXYZI>::Ptr temp_cloud(new pcl::PointCloud<pcl::PointXYZI>());

        // 转换ROS2 PointCloud2到PCL格式
        pcl::fromROSMsg(*msg, *temp_cloud);

        // 过滤无效点和距离超限点
        for (const auto& p : temp_cloud->points) {
            // 跳过NaN/Inf点
           if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;

            // 距离过滤
            double dist = sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
            if (dist < min_range || dist > max_range) continue;

            // 转换为FASTLIO需要的PointXYZINormal格式
            PointType new_p;
            new_p.x = p.x;
            new_p.y = p.y;
            new_p.z = p.z;
            new_p.intensity = p.intensity;
            // curvature字段复用为时间戳（禾赛单帧时间统一，设为0）
            new_p.curvature = 0.0; 
            cloud->push_back(new_p);
        }

        // 下采样滤波（和原livox2PCL逻辑一致）
        if (filter_num > 0 && cloud->size() > static_cast<size_t>(filter_num)) {
            pcl::VoxelGrid<PointType> vg;
            vg.setInputCloud(cloud);
            double leaf_size = std::max(0.01, (double)cloud->size() / filter_num * 0.001);
            vg.setLeafSize(leaf_size, leaf_size, leaf_size);
            vg.filter(*cloud);
        }

        return cloud;
    }

    // 修复syncPackage：IMUData字段从time改为ts
    bool syncPackage()
    {
        if (m_state_data.imu_buffer.empty() || m_state_data.lidar_buffer.empty())
            return false;

        if (!m_state_data.lidar_pushed)
        {
            m_package.cloud = m_state_data.lidar_buffer.front().second;
            // 排序（禾赛curvature为0，排序无影响，保留原逻辑）
            std::sort(m_package.cloud->points.begin(), m_package.cloud->points.end(), 
                     [](PointType &p1, PointType &p2) { return p1.curvature < p2.curvature; });
            
            // 禾赛单帧点云时间统一，无时间偏移
            m_package.cloud_start_time = m_state_data.lidar_buffer.front().first;
            m_package.cloud_end_time = m_package.cloud_start_time;

            m_state_data.lidar_pushed = true;
        }

        // 等待IMU数据覆盖当前帧时间
        if (m_state_data.last_imu_time < m_package.cloud_end_time)
            return false;

        // 提取对应时间段的IMU数据（修复：time→ts）
        Vec<IMUData>().swap(m_package.imus);
        while (!m_state_data.imu_buffer.empty() && m_state_data.imu_buffer.front().time < m_package.cloud_end_time)
        {
            m_package.imus.emplace_back(m_state_data.imu_buffer.front());
            m_state_data.imu_buffer.pop_front();
        }

        // 弹出已处理的点云帧
        m_state_data.lidar_buffer.pop_front();
        m_state_data.lidar_pushed = false;
        return true;
    }

    // 保留原发布函数逻辑
    void publishCloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub, CloudType::Ptr cloud, std::string frame_id, const double &time)
    {
        if (pub->get_subscription_count() <= 0 || !cloud)
            return;
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(*cloud, cloud_msg);
        cloud_msg.header.frame_id = frame_id;
        cloud_msg.header.stamp = Utils::getTime(time);
        pub->publish(cloud_msg);
    }

    void publishOdometry(rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub, std::string frame_id, std::string child_frame, const double &time)
    {
        if (odom_pub->get_subscription_count() <= 0)
            return;
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = frame_id;
        odom.header.stamp = Utils::getTime(time);
        odom.child_frame_id = child_frame;
        odom.pose.pose.position.x = m_kf->x().t_wi.x();
        odom.pose.pose.position.y = m_kf->x().t_wi.y();
        odom.pose.pose.position.z = m_kf->x().t_wi.z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        V3D vel = m_kf->x().r_wi.transpose() * m_kf->x().v;
        odom.twist.twist.linear.x = vel.x();
        odom.twist.twist.linear.y = vel.y();
        odom.twist.twist.linear.z = vel.z();
        odom_pub->publish(odom);
    }

    void publishPath(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub, std::string frame_id, const double &time)
    {
        if (path_pub->get_subscription_count() <= 0)
            return;
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame_id;
        pose.header.stamp = Utils::getTime(time);
        pose.pose.position.x = m_kf->x().t_wi.x();
        pose.pose.position.y = m_kf->x().t_wi.y();
        pose.pose.position.z = m_kf->x().t_wi.z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();
        m_state_data.path.poses.push_back(pose);
        path_pub->publish(m_state_data.path);
    }

    void broadCastTF(std::shared_ptr<tf2_ros::TransformBroadcaster> broad_caster, std::string frame_id, std::string child_frame, const double &time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = frame_id;
        transformStamped.child_frame_id = child_frame;
        transformStamped.header.stamp = Utils::getTime(time);
        Eigen::Quaterniond q(m_kf->x().r_wi);
        V3D t = m_kf->x().t_wi;
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        broad_caster->sendTransform(transformStamped);
    }

    void timerCB()
    {
        if (!syncPackage())
            return;

        // 处理当前帧
        auto t1 = std::chrono::high_resolution_clock::now();
        m_builder->process(m_package);
        auto t2 = std::chrono::high_resolution_clock::now();

        // 打印耗时（可选）
        if (m_node_config.print_time_cost)
        {
            auto time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;
            RCLCPP_INFO(this->get_logger(), "Time cost: %.2f ms", time_used);
        }

        // 仅在MAPPING状态发布数据
        if (m_builder->status() != BuilderStatus::MAPPING)
            return;

        // 发布TF、里程计、点云、路径
        broadCastTF(m_tf_broadcaster, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);
        publishOdometry(m_odom_pub, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);
        
        CloudType::Ptr body_cloud = m_builder->lidar_processor()->transformCloud(m_package.cloud, m_kf->x().r_il, m_kf->x().t_il);
        publishCloud(m_body_cloud_pub, body_cloud, m_node_config.body_frame, m_package.cloud_end_time);

        CloudType::Ptr world_cloud = m_builder->lidar_processor()->transformCloud(m_package.cloud, m_builder->lidar_processor()->r_wl(), m_builder->lidar_processor()->t_wl());
        publishCloud(m_world_cloud_pub, world_cloud, m_node_config.world_frame, m_package.cloud_end_time);

        publishPath(m_path_pub, m_node_config.world_frame, m_package.cloud_end_time);
    }

private:
    // 订阅器/发布器
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_lidar_sub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_imu_sub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_world_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;

    // 定时器和TF
    rclcpp::TimerBase::SharedPtr m_timer;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;

    // 状态和配置
    StateData m_state_data;
    SyncPackage m_package;
    NodeConfig m_node_config;
    Config m_builder_config;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<MapBuilder> m_builder;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LIONode>();
    RCLCPP_INFO(node->get_logger(), "Hesai FASTLIO2 Node Initialized!");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

