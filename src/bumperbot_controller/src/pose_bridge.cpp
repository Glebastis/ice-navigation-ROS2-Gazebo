#include <cmath>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.h>


class PoseBridge : public rclcpp::Node
{
public:
    PoseBridge() : Node("pose_bridge")
    {
        odom_topic_     = declare_parameter<std::string>("odom_topic", "/bumperbot_controller/odom");
        parent_frame_   = declare_parameter<std::string>("parent_frame", "odom");
        child_frame_    = declare_parameter<std::string>("child_frame", "base_footprint");
        publish_tf_     = declare_parameter<bool>("publish_tf", false);
        path_enable_    = declare_parameter<bool>("path_enable", true);
        path_topic_     = declare_parameter<std::string>("path_topic", "/frames/path");
        flatten_2d_     = declare_parameter<bool>("flatten_2d", true);
        path_min_step_  = declare_parameter<double>("path_min_step", 0.01);
        path_max_poses_ = declare_parameter<int>("path_max_poses", 5000);
        path_every_     = declare_parameter<int>("path_publish_every", 5);

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        if (path_enable_) {
            path_.header.frame_id = parent_frame_;
            path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_, 10);
        }

        sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic_, rclcpp::QoS(20),
            std::bind(&PoseBridge::onOdom, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(),
                    "%s -> %s | in: %s | tf: %s | path: %s",
                    parent_frame_.c_str(), child_frame_.c_str(), odom_topic_.c_str(),
                    publish_tf_ ? "on" : "off",
                    path_enable_ ? path_topic_.c_str() : "off");
    }

private:
    void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        double x = msg->pose.pose.position.x;
        double y = msg->pose.pose.position.y;
        double z = flatten_2d_ ? 0.0 : msg->pose.pose.position.z;

        const auto &q_in = msg->pose.pose.orientation;
        double qx = q_in.x, qy = q_in.y, qz = q_in.z, qw = q_in.w;
        if (flatten_2d_) {
            // Гарантированно 2D: только yaw, без крена и тангажа
            const double yaw = std::atan2(
                2.0 * (q_in.w * q_in.z + q_in.x * q_in.y),
                1.0 - 2.0 * (q_in.y * q_in.y + q_in.z * q_in.z));
            qx = 0.0;
            qy = 0.0;
            qz = std::sin(0.5 * yaw);
            qw = std::cos(0.5 * yaw);
        }

        if (publish_tf_) {
            geometry_msgs::msg::TransformStamped t;
            // ВАЖНО: штамп источника, а не now() — иначе TF «плавает»
            // относительно /odometry и tf2_echo показывает расхождение
            t.header.stamp    = msg->header.stamp;
            t.header.frame_id = parent_frame_;
            t.child_frame_id  = child_frame_;
            t.transform.translation.x = x;
            t.transform.translation.y = y;
            t.transform.translation.z = z;
            t.transform.rotation.x = qx;
            t.transform.rotation.y = qy;
            t.transform.rotation.z = qz;
            t.transform.rotation.w = qw;
            tf_broadcaster_->sendTransform(t);
        }

        if (!path_enable_) { return; }

        // Прореживание: точка добавляется, только если уехали дальше path_min_step
        if (!path_.poses.empty()) {
            const auto &last = path_.poses.back().pose.position;
            if (std::hypot(x - last.x, y - last.y) < path_min_step_) {
                path_.poses.back().header.stamp = msg->header.stamp;
                maybePublishPath(msg->header.stamp);
                return;
            }
        }

        geometry_msgs::msg::PoseStamped ps;
        ps.header = msg->header;
        ps.header.frame_id = parent_frame_;
        ps.pose.position.x = x;
        ps.pose.position.y = y;
        ps.pose.position.z = z;
        ps.pose.orientation.x = qx;
        ps.pose.orientation.y = qy;
        ps.pose.orientation.z = qz;
        ps.pose.orientation.w = qw;
        path_.poses.push_back(ps);

        if (path_max_poses_ > 0 &&
            path_.poses.size() > static_cast<size_t>(path_max_poses_)) {
            path_.poses.erase(path_.poses.begin());
        }
        maybePublishPath(msg->header.stamp);
    }

    void maybePublishPath(const builtin_interfaces::msg::Time &stamp)
    {
        if (path_every_ > 1 && (++counter_ % path_every_) != 0) {
            // всё равно обновим штамп, чтобы Path не считался «замороженным»
            path_.header.stamp = stamp;
            return;
        }
        path_.header.stamp = stamp;
        path_pub_->publish(path_);
    }

    std::string odom_topic_, parent_frame_, child_frame_, path_topic_;
    bool publish_tf_{false}, path_enable_{true}, flatten_2d_{true};
    double path_min_step_{0.01};
    int path_max_poses_{5000};
    int path_every_{5};
    int counter_{0};

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    nav_msgs::msg::Path path_;
};


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PoseBridge>());
    rclcpp::shutdown();
    return 0;
}
