#include <rclcpp_components/register_node_macro.hpp>
#include "hal_vslam/mock_vio.hpp"

namespace hal_vslam {

MockVIO::MockVIO(const rclcpp::NodeOptions & options) : Node("mock_vio", options) {
    ground_truth_sub_ = create_subscription<nav_msgs::msg::Odometry>(groundTruthTopic, rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr & msg) {groundTruthCallback(msg);}
    );
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odomTopic, 10);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    publishMapToOdom();

    tf_timer_ = create_timer(TfPeriod, [this]() {publishTf();});
    odom_timer_ = create_timer(OdomPeriod, [this]() {publishOdom();});

    RCLCPP_INFO(get_logger(), "MockVIO: %s -> TF %s->%s->%s + %s",
        groundTruthTopic, mapFrame, odomFrame, baseFrame, odomTopic);
}

void MockVIO::groundTruthCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg) {
    last_odom_ = *msg;
    has_pose_ = true;
}

void MockVIO::publishMapToOdom() {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = mapFrame;
    tf.child_frame_id = odomFrame;
    tf.transform.rotation.w = 1.0;
    static_tf_broadcaster_->sendTransform(tf);
}

void MockVIO::publishTf() {
    if (!has_pose_) {
        return;
    }
    const auto & pose = last_odom_.pose.pose;
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = odomFrame;
    tf.child_frame_id = baseFrame;
    tf.transform.translation.x = pose.position.x;
    tf.transform.translation.y = pose.position.y;
    tf.transform.translation.z = pose.position.z;
    tf.transform.rotation = pose.orientation;
    tf_broadcaster_->sendTransform(tf);
}

void MockVIO::publishOdom() {
    if (!has_pose_) {
        return;
    }
    nav_msgs::msg::Odometry odom = last_odom_;
    odom.header.stamp = now();
    odom.header.frame_id = odomFrame;
    odom.child_frame_id = baseFrame;
    odom_pub_->publish(odom);
}

}

RCLCPP_COMPONENTS_REGISTER_NODE(hal_vslam::MockVIO)
