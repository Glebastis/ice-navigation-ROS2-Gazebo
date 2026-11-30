#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <gazebo_msgs/msg/model_states.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>


class GroundTruthNode : public rclcpp::Node
{
public:
    GroundTruthNode() : Node("ground_truth_node")
    {
        model_name_     = declare_parameter<std::string>("model_name", "bumperbot");
        parent_frame_   = declare_parameter<std::string>("parent_frame", "world");
        child_frame_    = declare_parameter<std::string>("child_frame", "base_footprint_gt");
        publish_tf_     = declare_parameter<bool>("publish_tf", true);
        flat_2d_        = declare_parameter<bool>("flat_2d", true);
        publish_anchor_ = declare_parameter<bool>("publish_odom_anchor", true);
        odom_frame_     = declare_parameter<std::string>("odom_frame", "odom");
        anchor_delay_   = declare_parameter<double>("anchor_delay_sec", 0.0);

        const std::string override_topic =
            declare_parameter<std::string>("model_states_topic", "");

        std::vector<std::string> candidates;
        if (!override_topic.empty()) {
            candidates.push_back(override_topic);
        } else {
            candidates = {"/gazebo/model_states", "/model_states"};
        }

        for (const auto &topic : candidates) {
            RCLCPP_INFO(get_logger(), "Subscribing to ModelStates on [%s]", topic.c_str());
            subs_.push_back(create_subscription<gazebo_msgs::msg::ModelStates>(
                topic, rclcpp::QoS(10),
                std::bind(&GroundTruthNode::onModelStates, this, std::placeholders::_1)));
        }

        pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/bumperbot_controller/odom_ground_truth", 10);

        tf_        = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

        odom_.header.frame_id = parent_frame_;
        odom_.child_frame_id  = child_frame_;

        // Якорь world->odom публикуем периодически, а не однократно.
        // StaticTransformBroadcaster в rclcpp не переотправляет латч
        // новым подписчикам, поэтому RViz, запущенный позже, якоря не видит.
        // Повтор раз в 500 мс гарантирует, что любой подписчик получит его
        // в течение полсекунды после подключения.
        anchor_timer_ = create_wall_timer(
            std::chrono::milliseconds(1000),
            std::bind(&GroundTruthNode::publishAnchor, this));
    }

private:
    static double yawOf(const geometry_msgs::msg::Quaternion & q)
    {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }

    void onModelStates(const gazebo_msgs::msg::ModelStates::SharedPtr msg)
    {
        int idx = -1;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            if (msg->name[i] == model_name_) { idx = static_cast<int>(i); break; }
        }
        if (idx < 0) { return; }

        const auto & pose  = msg->pose[idx];
        const auto & twist = msg->twist[idx];
        const auto now_t   = now();

        if (!got_first_msg_) {
            got_first_msg_ = true;
            first_msg_time_ = now_t;
            RCLCPP_INFO(get_logger(), "First ModelStates: %zu models, '%s' at index %d",
                        msg->name.size(), model_name_.c_str(), idx);
            RCLCPP_INFO(get_logger(), "Robot spawned at (%.3f, %.3f, %.3f), yaw %.3f",
                        pose.position.x, pose.position.y, pose.position.z,
                        yawOf(pose.orientation));
        }

        // ---- 1. ground truth в world ----
        odom_.header.stamp = now_t;
        odom_.pose.pose    = pose;
        odom_.twist.twist.linear  = twist.linear;
        odom_.twist.twist.angular = twist.angular;
        if (flat_2d_) {
            odom_.pose.pose.position.z = 0.0;
        }
        pub_->publish(odom_);

        if (publish_tf_) {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp    = now_t;
            t.header.frame_id = parent_frame_;
            t.child_frame_id  = child_frame_;
            t.transform.translation.x = pose.position.x;
            t.transform.translation.y = pose.position.y;
            t.transform.translation.z = flat_2d_ ? 0.0 : pose.position.z;
            t.transform.rotation      = pose.orientation;
            if (flat_2d_) {
                const double yaw = yawOf(pose.orientation);
                t.transform.rotation.x = 0.0;
                t.transform.rotation.y = 0.0;
                t.transform.rotation.z = std::sin(0.5 * yaw);
                t.transform.rotation.w = std::cos(0.5 * yaw);
            }
            tf_->sendTransform(t);
        }

        // ---- 2. якорь world -> odom ----
        if (publish_anchor_ && !anchored_ &&
            (now_t - first_msg_time_).seconds() >= anchor_delay_) {
            anchor_tf_.header.frame_id = parent_frame_;
            anchor_tf_.child_frame_id  = odom_frame_;
            anchor_tf_.transform.translation.x = pose.position.x;
            anchor_tf_.transform.translation.y = pose.position.y;
            anchor_tf_.transform.translation.z = 0.0;
            const double yaw = yawOf(pose.orientation);
            anchor_tf_.transform.rotation.x = 0.0;
            anchor_tf_.transform.rotation.y = 0.0;
            anchor_tf_.transform.rotation.z = std::sin(0.5 * yaw);
            anchor_tf_.transform.rotation.w = std::cos(0.5 * yaw);
            anchored_ = true;
            publishAnchor();
            RCLCPP_INFO(get_logger(),
                        "Anchor latched: %s -> %s = (%.3f, %.3f, yaw %.3f)",
                        parent_frame_.c_str(), odom_frame_.c_str(),
                        pose.position.x, pose.position.y, yaw);
        }
    }

    void publishAnchor()
    {
        if (!anchored_) { return; }
        anchor_tf_.header.stamp = now();
        static_tf_->sendTransform(anchor_tf_);
    }

    std::string model_name_, parent_frame_, child_frame_, odom_frame_;
    bool publish_tf_{true}, flat_2d_{true}, publish_anchor_{true};
    double anchor_delay_{0.5};
    bool got_first_msg_{false};
    bool anchored_{false};
    rclcpp::Time first_msg_time_{0, 0, RCL_ROS_TIME};

    std::vector<rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr> subs_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
    nav_msgs::msg::Odometry odom_;
    geometry_msgs::msg::TransformStamped anchor_tf_;
    rclcpp::TimerBase::SharedPtr anchor_timer_;
    int anchor_repeat_count_{0};
};


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundTruthNode>());
    rclcpp::shutdown();
    return 0;
}
