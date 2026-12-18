#include "rclcpp/rclcpp.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/segmentation/segment_differences.h>
#include <pcl/search/kdtree.h>

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "pcl_obstacle_point_subtraction/isolated_cluster_filter.hpp"

class ObstacleSubNode : public rclcpp::Node {
private:
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_obstacles_publisher_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // 配置值统一由 launch 加载的 YAML 提供，CPP 中只保留成员及参数类型。
    double distance_threshold_;
    unsigned int isolated_cluster_max_points_;
    double isolated_cluster_radius_;
    double robot_radius_;
    double horizon_;
    std::string static_pcd_file_;
    std::string input_topic_;
    std::string output_topic_;
    std::string base_frame_;
    std::string map_frame_;

    // 全局静态点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr static_cloud_;
    // 动态障碍物点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud_;
    // 转换后的PCL类型点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud_pcl_;
    pcl::search::Search<pcl::PointXYZ>::Ptr background_tree_;

public:
    ObstacleSubNode(const std::string& node_name): Node(node_name) {
      
        // 声明参数类型并读取 YAML 值；漏配参数时直接报告错误，不使用隐藏默认值。
        distance_threshold_ = this->declare_parameter<double>("distance_threshold");

        const auto max_points = this->declare_parameter<std::int64_t>("isolated_cluster_max_points");
        if (max_points < 0 || max_points > std::numeric_limits<unsigned int>::max()) {
            throw std::invalid_argument("isolated_cluster_max_points 必须为非负整数且在 unsigned int 范围内");
        }
        isolated_cluster_max_points_ = static_cast<unsigned int>(max_points);
        isolated_cluster_radius_ = this->declare_parameter<double>("isolated_cluster_radius");
        if (!std::isfinite(isolated_cluster_radius_) || isolated_cluster_radius_ <= 0.0) {
            throw std::invalid_argument("isolated_cluster_radius 必须为大于 0 的有限距离 [m]");
        }

        static_pcd_file_ = this->declare_parameter<std::string>("pcd_file_path");
        input_topic_ = this->declare_parameter<std::string>("input_cloud_topic");
        output_topic_ = this->declare_parameter<std::string>("output_cloud_topic");
        base_frame_ = this->declare_parameter<std::string>("base_frame");
        map_frame_ = this->declare_parameter<std::string>("map_frame");

        this->tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        this->tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);

        // 加载静态点云
        static_cloud_ = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(static_pcd_file_, *static_cloud_) == -1) {
            RCLCPP_ERROR(this->get_logger(), "无法读取文件 %s", static_pcd_file_.c_str());
        }

        // 当前仿真 PCD 的坐标与 odom 重合；这里只标记坐标系，不再次平移地图。
        static_cloud_->header.frame_id = map_frame_;
        RCLCPP_INFO(this->get_logger(), "Loaded background point cloud with %zu points.", static_cast<size_t>(static_cloud_->size()));

        // 初始化动态障碍物点云
        obstacle_cloud_ = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());
        current_cloud_pcl_ = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());

        // 只排队最新扫描；保留采样时间，避免积压点云被下游新鲜度检查拒收。
        cloud_subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic_, rclcpp::QoS(rclcpp::KeepLast(1)),
            std::bind(&ObstacleSubNode::inputCloudCallback, this, std::placeholders::_1)
        );

        dynamic_obstacles_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            output_topic_, rclcpp::QoS(rclcpp::KeepLast(1)));

        // SegmentDifferences::segment() 每帧都会重建背景 KD 树。
        // 背景固定，建树一次并复用相同的差分算法，避免旧扫描积压。
        background_tree_.reset(new pcl::search::KdTree<pcl::PointXYZ>(false));
        if (!static_cloud_->empty()) background_tree_->setInputCloud(static_cloud_);
    }

    static Eigen::Affine3f asAffine(const geometry_msgs::msg::TransformStamped& tf) {
        const auto& t = tf.transform.translation;
        const auto& q = tf.transform.rotation;
        return Eigen::Translation3f(t.x, t.y, t.z) * Eigen::Quaternionf(q.w, q.x, q.y, q.z);
    }

    // 处理输入的点云
    void inputCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {

        if (msg->header.frame_id.empty()) {
            RCLCPP_WARN(this->get_logger(), "跳过点云: header.frame_id 为空!");
            return;
        }

        // 原始雷达帧和已配准点云都以消息头为准，两次变换使用同一采样时刻。
        const rclcpp::Time stamp(msg->header.stamp);
        const auto timeout = rclcpp::Duration::from_seconds(0.05);
        Eigen::Affine3f map_from_cloud, base_from_map;
        try {
            map_from_cloud = asAffine(tf_buffer_->lookupTransform(
                map_frame_, msg->header.frame_id, stamp, timeout));
            base_from_map = asAffine(tf_buffer_->lookupTransform(
                base_frame_, map_frame_, stamp, timeout));
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "跳过点云 %s -> %s -> %s，采样时刻 TF 不可用: %s",
                msg->header.frame_id.c_str(), map_frame_.c_str(), base_frame_.c_str(), e.what());
            return;
        }

        pcl::fromROSMsg(*msg, *current_cloud_pcl_);
        pcl::PointCloud<pcl::PointXYZ> cloud_in_map;
        if (!current_cloud_pcl_->empty()) {
            pcl::transformPointCloud(*current_cloud_pcl_, cloud_in_map, map_from_cloud);
        }

        // 与 SegmentDifferences 相同的最近邻差分；阈值仍为距离平方。
        if (static_cloud_->empty())
            *obstacle_cloud_ = cloud_in_map;
        else
            pcl::getPointCloudDifference(
                cloud_in_map, distance_threshold_ * distance_threshold_, background_tree_, *obstacle_cloud_
            );

        // 只在当前帧差分点之间判断连通性。全部滤除时仍然发布空帧，清除旧代价。
        pcl_obstacle_point_subtraction::removeIsolatedClusters(
            obstacle_cloud_, isolated_cluster_max_points_, isolated_cluster_radius_);

        // 将差分结果返回到采样时刻的车体系。
        pcl::PointCloud<pcl::PointXYZ> obstacle_cloud_in_footprint;
        if (!obstacle_cloud_->empty()) {
            pcl::transformPointCloud(*obstacle_cloud_, obstacle_cloud_in_footprint, base_from_map);
        }

        int filtered_points = 0;
        int total_points = 0;
        pcl::PointCloud<pcl::PointXYZ> filtered_cloud_footprint;
        for (const auto &point : cloud_in_footprint)
        {
            float distance = std::hypot(point.x, point.y);
            if (distance >= robot_radius_ && point.z > min_lidar_height_ && point.z < max_lidar_height_)
            {
                filtered_cloud_footprint.push_back(point);
                total_points++;
            }
            else
            {
                filtered_points++;
            }
        }

        sensor_msgs::msg::PointCloud2 obstacle_msg;
        pcl::toROSMsg(obstacle_cloud_in_footprint, obstacle_msg);
        obstacle_msg.header = msg->header; // 保留原单帧点云的采样时间
        obstacle_msg.header.frame_id = base_frame_;
        dynamic_obstacles_publisher_->publish(obstacle_msg);
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ObstacleSubNode>("obstacle_sub");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
