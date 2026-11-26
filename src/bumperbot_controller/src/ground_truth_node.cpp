#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <gazebo_msgs/msg/model_states.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>


class GroundTruthNode : public rclcpp::Node
{
public:
    GroundTruthNode() : Node("ground_truth_node")
    {
        declare_parameter("model_name", "bumperbot");
        declare_parameter("child_frame", "base_footprint_gt");
        declare_parameter("publish_tf", false);
        // В ROS 2 Humble gazebo_plugins публикует /model_states БЕЗ /gazebo.
        // Пробуем оба варианта: то, что реально придёт, и будет использоваться.
        declare_parameter("model_states_topic", "");

        model_name_  = get_parameter("model_name").as_string();
        child_frame_ = get_parameter("child_frame").as_string();
        publish_tf_  = get_parameter("publish_tf").as_bool();

        const std::string override_topic = get_parameter("model_states_topic").as_string();
        std::vector<std::string> candidates;
        if (!override_topic.empty()) {
            candidates.push_back(override_topic);
        } else {
            candidates = {"/gazebo/model_states", "/model_states"};
        }

        for (const auto &topic : candidates) {
            RCLCPP_INFO(get_logger(), "Subscribing to ModelStates on [%s]", topic.c_str());
            subs_.push_back(create_subscription<gazebo_msgs::msg::ModelStates>(
                topic, 10,
                std::bind(&GroundTruthNode::callback, this, std::placeholders::_1)));
        }

        pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/bumperbot_controller/odom_ground_truth", 10);

        tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        odom_.header.frame_id = "odom";
        odom_.child_frame_id  = child_frame_;
    }

private:
    void callback(const gazebo_msgs::msg::ModelStates::SharedPtr msg)
    {
        int idx = -1;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            if (msg->name[i] == model_name_) { idx = static_cast<int>(i); break; }
        }
        if (idx < 0) { return; }
        if (!got_first_msg_) {
            got_first_msg_ = true;
            RCLCPP_INFO(get_logger(), "First ModelStates received: %zu models, bumperbot at index %d",
                        msg->name.size(), idx);
        }

        const auto &pose = msg->pose[idx];
        const auto &twist = msg->twist[idx];

        odom_.header.stamp = now();
        odom_.pose.pose.position  = pose.position;
        odom_.pose.pose.orientation = pose.orientation;
        odom_.twist.twist.linear = twist.linear;
        odom_.twist.twist.angular = twist.angular;
        pub_->publish(odom_);

        if (publish_tf_) {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp    = odom_.header.stamp;
            t.header.frame_id = "odom";
            t.child_frame_id  = child_frame_;
            t.transform.translation.x = pose.position.x;
            t.transform.translation.y = pose.position.y;
            t.transform.translation.z = pose.position.z;
            t.transform.rotation      = pose.orientation;
            tf_->sendTransform(t);
        }
    }

    std::string model_name_{"bumperbot"};
    std::string child_frame_{"base_footprint_gt"};
    bool publish_tf_{false};
    std::vector<rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr> subs_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    nav_msgs::msg::Odometry odom_;
    bool got_first_msg_{false};
};


int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundTruthNode>());
    rclcpp::shutdown();
    return 0;
}
