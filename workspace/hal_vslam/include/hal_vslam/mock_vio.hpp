#pragma once
#include <chrono>
#include <memory>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

// MockVIO - lekki zamiennik isaac_ros_cuvslam w symulacji.
// Bierze pozę łazika z Gazebo (OdometryPublisher -> ros_gz_bridge -> /sim/ground_truth/odometry)
// i publikuje to, co publikuje cuVSLAM:
//   TF map -> odom             statyczny, tożsamość (wysyłany raz)
//   TF odom -> base_footprint  poza robota w świecie Gazebo (timer TfPeriod)
//   /visual_slam/tracking/odometry (nav_msgs/Odometry)     (timer OdomPeriod)

namespace hal_vslam {
constexpr const char* mapFrame = "map";
constexpr const char* odomFrame = "odom";
constexpr const char* baseFrame = "base_footprint";

constexpr const char* groundTruthTopic = "/sim/ground_truth/odometry";
constexpr const char* odomTopic = "/visual_slam/tracking/odometry";

class MockVIO : public rclcpp::Node {
public:
    std::chrono::milliseconds TfPeriod{20};
    std::chrono::milliseconds OdomPeriod{20};


    explicit MockVIO(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    void groundTruthCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);
    void publishTf();
    void publishOdom();
    void publishMapToOdom();

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ground_truth_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr tf_timer_;
    rclcpp::TimerBase::SharedPtr odom_timer_;

    nav_msgs::msg::Odometry last_odom_;
    bool has_pose_{false};
};

}
