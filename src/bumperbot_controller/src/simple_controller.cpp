#include "bumperbot_controller/simple_controller.hpp"

#include <tf2/LinearMath/Quaternion.h>

#include <chrono>
#include <algorithm>
#include <cmath>
#include <functional>


using std::placeholders::_1;


SimpleController::SimpleController(const std::string& name)
    : Node(name)
    , wheel_radius_(0.033)
    , wheel_separation_(0.17)
    , right_wheel_prev_pos_(0.0)
    , left_wheel_prev_pos_(0.0)
    , x_(0.0)
    , y_(0.0)
    , theta_(0.0)
    , first_msg_(true)
    , cmd_timeout_(1.0)
    , got_cmd_(false)
    , last_cmd_nonzero_(false)
{
    declare_parameter("wheel_radius", 0.033);
    declare_parameter("wheel_separation", 0.17);
    declare_parameter("output_topic", "/cmd_vel_raw");
    declare_parameter("publish_tf", true);
    declare_parameter("cmd_timeout", 1.0);

    wheel_radius_     = get_parameter("wheel_radius").as_double();
    wheel_separation_ = get_parameter("wheel_separation").as_double();
    publish_tf_        = get_parameter("publish_tf").as_bool();
    cmd_timeout_ = get_parameter("cmd_timeout").as_double();
    
    const std::string output_topic = get_parameter("output_topic").as_string();

    RCLCPP_INFO_STREAM(get_logger(), "Using wheel radius     " << wheel_radius_);
    RCLCPP_INFO_STREAM(get_logger(), "Using wheel separation " << wheel_separation_);
    RCLCPP_INFO_STREAM(get_logger(), "Publish TF             " << (publish_tf_ ? "true" : "false"));

    // Подписка на телеоп (TwistStamped) и публикация в /cmd_vel (Twist)
    vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/cmd_vel_teleop", 10,
        std::bind(&SimpleController::velCallback, this, _1));

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic, 10);

    last_cmd_time_ = get_clock()->now();
    if (cmd_timeout_ > 0.0) {
        cmd_watchdog_ = create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&SimpleController::cmdWatchdog, this));
    }

    // Одометрия из /joint_states
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        std::bind(&SimpleController::jointCallback, this, _1));

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
        "/bumperbot_controller/odom", 10);

    // Инвариантные поля одометрии
    odom_msg_.header.frame_id = "odom";
    odom_msg_.child_frame_id  = "base_footprint";
    odom_msg_.pose.pose.orientation.x = 0.0;
    odom_msg_.pose.pose.orientation.y = 0.0;
    odom_msg_.pose.pose.orientation.z = 0.0;
    odom_msg_.pose.pose.orientation.w = 1.0;

    // TF
    transform_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    transform_stamped_.header.frame_id = "odom";
    transform_stamped_.child_frame_id  = "base_footprint";

    prev_time_ = get_clock()->now();
}


int SimpleController::findJointIndex(const sensor_msgs::msg::JointState &msg,
                                     const std::string &name)
{
    for (size_t i = 0; i < msg.name.size(); ++i) {
        if (msg.name[i] == name) {
            return static_cast<int>(i);
        }
    }
    return -1;
}


void SimpleController::velCallback(const geometry_msgs::msg::TwistStamped &msg)
{
    last_cmd_time_ = get_clock()->now();
    got_cmd_ = true;
    last_cmd_nonzero_ = std::abs(msg.twist.linear.x) > 1e-3 ||
                        std::abs(msg.twist.linear.y) > 1e-3 ||
                        std::abs(msg.twist.angular.z) > 1e-3;

    geometry_msgs::msg::Twist cmd;
    cmd.linear = msg.twist.linear;
    cmd.angular = msg.twist.angular;

    // === НОРМАЛИЗАЦИЯ СКОРОСТЕЙ КОЛЁС ===
    // Вычисляем, какую скорость получит каждое колесо при данной команде.
    // Если хотя бы одно колесо превышает физический лимит, пропорционально
    // уменьшаем ОБЕ команды (линейную и угловую), сохраняя их соотношение.
    // Это предотвращает насыщение в плагине diff_drive и «схлопывание» поворота.
    const double half_sep = wheel_separation_ / 2.0;
    const double v_left  = cmd.linear.x - (cmd.angular.z * half_sep);
    const double v_right = cmd.linear.x + (cmd.angular.z * half_sep);

    // Максимальная скорость колеса (м/с). Подобрана так, чтобы робот
    // не пробуксовывал и не вставал на дыбы. Можно вынести в параметр.
    const double max_wheel_speed = 0.4;

    const double max_actual = std::max(std::abs(v_left), std::abs(v_right));
    if (max_actual > max_wheel_speed) {
        const double scale = max_wheel_speed / max_actual;
        cmd.linear.x *= scale;
        cmd.angular.z *= scale;
    }
    // ====================================

    cmd_vel_pub_->publish(cmd);
}


void SimpleController::cmdWatchdog()
{
    if (!got_cmd_ || !last_cmd_nonzero_) {
        return;
    }
    const double age = (get_clock()->now() - last_cmd_time_).seconds();
    if (age <= cmd_timeout_) {
        return;
    }
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    last_cmd_nonzero_ = false;
    RCLCPP_WARN(get_logger(),
                "Нет /cmd_vel_teleop %.2f с — публикую нулевую скорость", age);
}


void SimpleController::jointCallback(const sensor_msgs::msg::JointState &state)
{
    // 1. Индексы колёс по имени
    const int left_idx = findJointIndex(state, "wheel_left_joint");
    const int right_idx = findJointIndex(state, "wheel_right_joint");

    if (left_idx < 0 || right_idx < 0) return;
    if (state.position.size() <= static_cast<size_t>(std::max(left_idx, right_idx))) return;

    // 2. Время
    const rclcpp::Time msg_time = state.header.stamp;

    // 3. Первое сообщение: запоминаем позиции и СРАЗУ публикуем нулевую позу.
    //    Без этой публикации TF odom->base_footprint не существует, пока не
    //    придёт первая команда телеопа. slam_toolbox дропает сканы
    //    ("earlier than all the data in the transform cache"), map->odom
    //    появляется с задержкой в секунды, RViz не мэтчит фреймы.
    if (first_msg_) {
        left_wheel_prev_pos_ = state.position[left_idx];
        right_wheel_prev_pos_ = state.position[right_idx];
        prev_time_ = msg_time;
        first_msg_ = false;
        
        tf2::Quaternion q0;
        q0.setRPY(0.0, 0.0, theta_);

        odom_msg_.header.stamp = msg_time;
        odom_msg_.pose.pose.position.x = x_;
        odom_msg_.pose.pose.position.y = y_;
        odom_msg_.pose.pose.position.z = 0.0;
        odom_msg_.pose.pose.orientation.x = q0.getX();
        odom_msg_.pose.pose.orientation.y = q0.getY();
        odom_msg_.pose.pose.orientation.z = q0.getZ();
        odom_msg_.pose.pose.orientation.w = q0.getW();
        odom_msg_.twist.twist.linear.x  = 0.0;
        odom_msg_.twist.twist.angular.z = 0.0;
        odom_pub_->publish(odom_msg_);

        if (publish_tf_) {
            transform_stamped_.transform.translation.x = x_;
            transform_stamped_.transform.translation.y = y_;
            transform_stamped_.transform.translation.z = 0.0;
            transform_stamped_.transform.rotation.x = q0.getX();
            transform_stamped_.transform.rotation.y = q0.getY();
            transform_stamped_.transform.rotation.z = q0.getZ();
            transform_stamped_.transform.rotation.w = q0.getW();
            transform_stamped_.header.stamp = msg_time;
            transform_broadcaster_->sendTransform(transform_stamped_);
        }
        return;
    }


    const rclcpp::Duration dt = msg_time - prev_time_;
    if (dt.seconds() <= 1e-6) return;
    // 4. Приращения колёс (без шума — это «честная» одометрия)
    double dp_left  = state.position[left_idx]  - left_wheel_prev_pos_;
    double dp_right = state.position[right_idx] - right_wheel_prev_pos_;
    // Защита от «скачка» position на старте: при спавне сферы в пол
    // ODE может дать микро-проворот > физически возможного. Если колесо
    // физически не могло столько проехать за dt (скорость > 2 м/с + запас
    // на шум), считаем это скачком и обнуляем приращение.
    const double vmax_wheel = 30.0;   // рад/с, ~1 м/с при r=0.033
    const double dt_s = dt.seconds();
    const double dp_max = vmax_wheel * dt_s;
    if (std::abs(dp_left) > dp_max || std::abs(dp_right) > dp_max) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Скачок в /joint_states (dp=%.3f рад, предел %.3f) — пропускаю",
            std::max(std::abs(dp_left), std::abs(dp_right)), dp_max);
        left_wheel_prev_pos_  = state.position[left_idx];
        right_wheel_prev_pos_ = state.position[right_idx];
        prev_time_ = msg_time;
        return;
    }
    left_wheel_prev_pos_ = state.position[left_idx];
    right_wheel_prev_pos_ = state.position[right_idx];
    prev_time_ = msg_time;

    // 5. Скорости колёс
    const double fi_left = dp_left  / dt.seconds();
    const double fi_right = dp_right / dt.seconds();

    // 5a. Дед-зона: шум покоя ODE. Если оба колеса «почти стоят»,
    //     не интегрируем — иначе знакопеременный шум накапливает путь
    //     (у нас: 1 м за 24 с при стоящем роботе).
    //     Порог 0.01 рад/с ≈ 0.33 мм/с линейной скорости.
    constexpr double FI_DEADBAND = 0.01;   // рад/с
    if (std::abs(fi_left) < FI_DEADBAND && std::abs(fi_right) < FI_DEADBAND) {
        // prev_pos и prev_time уже обновлены выше
        // публикуем odom с прежней позой (чтобы topic hz не проседал)
        odom_msg_.header.stamp = msg_time;
        odom_msg_.twist.twist.linear.x  = 0.0;
        odom_msg_.twist.twist.angular.z = 0.0;
        odom_pub_->publish(odom_msg_);
        if (publish_tf_) {
            transform_stamped_.header.stamp = msg_time;
            transform_broadcaster_->sendTransform(transform_stamped_);
        }
        return;
    }

    // 6. Линейная и угловая скорости
    const double linear = (wheel_radius_ * fi_right + wheel_radius_ * fi_left) / 2.0;
    const double angular = (wheel_radius_ * fi_right - wheel_radius_ * fi_left) / wheel_separation_;

    // 7. Приращение позы
    const double d_s = (wheel_radius_ * dp_right + wheel_radius_ * dp_left) / 2.0;
    const double d_theta = (wheel_radius_ * dp_right - wheel_radius_ * dp_left) / wheel_separation_;

    theta_ += d_theta;
    x_ += d_s * std::cos(theta_);
    y_ += d_s * std::sin(theta_);

    // 8. Публикация одометрии
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, theta_);

    odom_msg_.header.stamp = msg_time;
    odom_msg_.pose.pose.position.x = x_;
    odom_msg_.pose.pose.position.y = y_;
    odom_msg_.pose.pose.orientation.x = q.getX();
    odom_msg_.pose.pose.orientation.y = q.getY();
    odom_msg_.pose.pose.orientation.z = q.getZ();
    odom_msg_.pose.pose.orientation.w = q.getW();
    odom_msg_.twist.twist.linear.x = linear;
    odom_msg_.twist.twist.angular.z = angular;
    odom_pub_->publish(odom_msg_);

    // 9. TF
    if (publish_tf_) {
        transform_stamped_.transform.translation.x = x_;
        transform_stamped_.transform.translation.y = y_;
        transform_stamped_.transform.rotation.x = q.getX();
        transform_stamped_.transform.rotation.y = q.getY();
        transform_stamped_.transform.rotation.z = q.getZ();
        transform_stamped_.transform.rotation.w = q.getW();
        transform_stamped_.header.stamp = msg_time;
        transform_broadcaster_->sendTransform(transform_stamped_);
    }
}


int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SimpleController>("simple_controller");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
