#include "bumperbot_controller/perturbation_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <string>
#include <vector>


using std::placeholders::_1;
using namespace std::chrono_literals;


PerturbationNode::PerturbationNode(const std::string& name)
    : Node(name)
    , enabled_(true)
    , cmd_timeout_sec_(0.5)
    , linear_noise_std_(0.02)
    , angular_noise_std_(0.05)
    , slip_ratio_(0.0)
    , slip_threshold_(0.01)
    , lateral_slip_gain_(0.0)
    , lateral_slip_frequency_(1.0)
    , bump_rate_(0.0)
    , bump_duration_(0.0)
    , bump_magnitude_(0.0)
    , bump_remaining_(0.0)
    , bump_linear_(0.0)
    , bump_angular_(0.0)
    , lateral_slip_phase_(0.0)
    , got_first_cmd_(false)
    , rng_(std::random_device{}())
    , gauss_(0.0, 1.0)
    , uniform_(0.0, 1.0)
{
    declareAllParameters();
    loadParameters();

    last_time_     = get_clock()->now();
    last_cmd_time_ = last_time_;

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&PerturbationNode::cmdCallback, this, _1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel_raw", 10);

    updateWatchdogTimer();

    // Пункт 3: параметры применяются на лету, без перезапуска:
    //   ros2 param set /perturbation_node enabled false
    //   ros2 param set /perturbation_node linear_noise_std 0.0
    param_callback_handle_ = add_on_set_parameters_callback(
        std::bind(&PerturbationNode::onParameterUpdate, this, _1));

    RCLCPP_INFO(get_logger(),
                "Perturbation node started (enabled=%s, cmd_timeout=%.2f s)",
                enabled_ ? "true" : "false", cmd_timeout_sec_);
    RCLCPP_INFO(get_logger(),
                "Runtime tuning: ros2 param set /perturbation_node <name> <value>");
}


void PerturbationNode::declareAllParameters()
{
    declare_parameter("enabled",                  true);
    declare_parameter("cmd_timeout_sec",          0.5);   // 0 = watchdog отключён
    declare_parameter("linear_noise_std",         0.02);
    declare_parameter("angular_noise_std",        0.05);
    declare_parameter("slip_ratio",               0.0);
    declare_parameter("slip_threshold",           0.01);
    declare_parameter("lateral_slip_gain",        0.0);
    declare_parameter("lateral_slip_frequency",   1.0);
    declare_parameter("bump_rate",                0.0);
    declare_parameter("bump_duration",            0.0);
    declare_parameter("bump_magnitude",           0.0);
}


void PerturbationNode::loadParameters()
{
    enabled_                 = get_parameter("enabled").as_bool();
    cmd_timeout_sec_         = get_parameter("cmd_timeout_sec").as_double();
    linear_noise_std_        = get_parameter("linear_noise_std").as_double();
    angular_noise_std_       = get_parameter("angular_noise_std").as_double();
    slip_ratio_              = get_parameter("slip_ratio").as_double();
    slip_threshold_          = get_parameter("slip_threshold").as_double();
    lateral_slip_gain_       = get_parameter("lateral_slip_gain").as_double();
    lateral_slip_frequency_  = get_parameter("lateral_slip_frequency").as_double();
    bump_rate_               = get_parameter("bump_rate").as_double();
    bump_duration_           = get_parameter("bump_duration").as_double();
    bump_magnitude_          = get_parameter("bump_magnitude").as_double();
}


rcl_interfaces::msg::SetParametersResult
PerturbationNode::onParameterUpdate(const std::vector<rclcpp::Parameter> &params)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    bool timer_dirty = false;
    bool reset_needed = false;

    auto non_negative = [&result](const rclcpp::Parameter &p, double &target) {
        const double value = p.as_double();
        if (value < 0.0) {
            result.successful = false;
            result.reason = "'" + p.get_name() + "' must be >= 0";
            return false;
        }
        target = value;
        return true;
    };

    for (const auto &p : params) {
        const std::string &name = p.get_name();
        try {
            if (name == "enabled") {
                enabled_ = p.as_bool();
                reset_needed = true;
            } else if (name == "cmd_timeout_sec") {
                if (!non_negative(p, cmd_timeout_sec_)) { return result; }
                timer_dirty = true;
            } else if (name == "linear_noise_std") {
                if (!non_negative(p, linear_noise_std_)) { return result; }
            } else if (name == "angular_noise_std") {
                if (!non_negative(p, angular_noise_std_)) { return result; }
            } else if (name == "slip_ratio") {
                const double value = p.as_double();
                if (value < 0.0 || value >= 1.0) {
                    result.successful = false;
                    result.reason = "'slip_ratio' must be in [0, 1)";
                    return result;
                }
                slip_ratio_ = value;
            } else if (name == "slip_threshold") {
                if (!non_negative(p, slip_threshold_)) { return result; }
            } else if (name == "lateral_slip_gain") {
                if (!non_negative(p, lateral_slip_gain_)) { return result; }
                if (lateral_slip_gain_ == 0.0) { reset_needed = true; }
            } else if (name == "lateral_slip_frequency") {
                if (!non_negative(p, lateral_slip_frequency_)) { return result; }
            } else if (name == "bump_rate") {
                if (!non_negative(p, bump_rate_)) { return result; }
                if (bump_rate_ == 0.0) { reset_needed = true; }
            } else if (name == "bump_duration") {
                if (!non_negative(p, bump_duration_)) { return result; }
            } else if (name == "bump_magnitude") {
                if (!non_negative(p, bump_magnitude_)) { return result; }
                if (bump_magnitude_ == 0.0) { reset_needed = true; }
            } else {
                continue;   // чужие параметры (use_sim_time и т.п.) не трогаем
            }
            RCLCPP_INFO(get_logger(), "parameter '%s' -> %s",
                        name.c_str(), p.value_to_string().c_str());
        } catch (const rclcpp::exceptions::InvalidParameterTypeException &e) {
            result.successful = false;
            result.reason = e.what();
            return result;
        }
    }

    if (timer_dirty) { updateWatchdogTimer(); }
    if (reset_needed) { resetPerturbState(); }

    return result;
}


void PerturbationNode::updateWatchdogTimer()
{
    if (cmd_timeout_sec_ <= 0.0) {
        if (watchdog_timer_) {
            watchdog_timer_.reset();
            RCLCPP_INFO(get_logger(), "watchdog disabled (cmd_timeout_sec = 0)");
        }
        return;
    }
    if (watchdog_timer_) {
        return;   // период тика от таймаута не зависит
    }

    // Пункт 6: таймер на часах УЗЛА (при use_sim_time:=true это часы симуляции),
    // поэтому "возраст команды" и период тика живут в одной шкале времени.
    // ВАЖНО: Node::create_timer(period, cb) всегда создаёт WALL-таймер,
    // поэтому используем свободную функцию rclcpp::create_timer с явными часами.
    watchdog_timer_ = rclcpp::create_timer(
        this,                      // NodeT&&
        get_clock(),               // Clock::SharedPtr
        rclcpp::Duration(100ms),   // период
        std::bind(&PerturbationNode::watchdogCallback, this));

    RCLCPP_INFO(get_logger(), "watchdog enabled (cmd_timeout = %.2f s)", cmd_timeout_sec_);
}


void PerturbationNode::resetPerturbState()
{
    bump_remaining_     = 0.0;
    bump_linear_        = 0.0;
    bump_angular_       = 0.0;
    lateral_slip_phase_ = 0.0;
    last_time_          = get_clock()->now();
}


void PerturbationNode::watchdogCallback()
{
    if (!got_first_cmd_ || cmd_timeout_sec_ <= 0.0) {
        return;
    }

    const double age = (get_clock()->now() - last_cmd_time_).seconds();
    if (age <= cmd_timeout_sec_) {
        return;   // команда свежая
    }

    // Команда устарела -> один раз публикуем нули и ждём следующей команды.
    geometry_msgs::msg::Twist zero_msg;
    cmd_pub_->publish(zero_msg);

    resetPerturbState();
    last_cmd_time_ = get_clock()->now();   // не спамим нулями каждый тик

    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "No /cmd_vel for %.2f s — publishing stop command", age);
}


void PerturbationNode::perturb(const geometry_msgs::msg::Twist &msg,
                               geometry_msgs::msg::Twist &out,
                               double dt)
{
    out = msg;

    // 0. «Мёртвая зона»: нулевую команду не возмущаем.
    //    Иначе шум (±0.1 м/с, ±0.2 рад/с) крутит робота на месте:
    //    Gazebo держит последнюю команду до следующей.
    if (std::abs(out.linear.x) < 1e-3 &&
        std::abs(out.linear.y) < 1e-3 &&
        std::abs(out.angular.z) < 1e-3) {
        out = geometry_msgs::msg::Twist();
        bump_remaining_     = 0.0;
        lateral_slip_phase_ = 0.0;
        return;
    }

    // 1. Продольное проскальзывание (bias, «съедает» часть скорости)
    if (std::abs(out.linear.x) > slip_threshold_ && slip_ratio_ > 0.0) {
        out.linear.x *= (1.0 - slip_ratio_);
    }

    // 2. Гауссов шум (нулевое среднее, не накапливается)
    if (linear_noise_std_ > 0.0) {
        out.linear.x += gauss_(rng_) * linear_noise_std_;
    }
    if (angular_noise_std_ > 0.0) {
        out.angular.z += gauss_(rng_) * angular_noise_std_;
    }

    // 3. Боковой снос -> угловое возмущение
    if (lateral_slip_gain_ > 0.0) {
        lateral_slip_phase_ += 2.0 * M_PI * lateral_slip_frequency_ * dt;
        if (lateral_slip_phase_ > 2.0 * M_PI) {
            lateral_slip_phase_ -= 2.0 * M_PI;
        }
        const double slip_component =
            lateral_slip_gain_ * out.linear.x * std::sin(lateral_slip_phase_);
        out.angular.z += slip_component;
    }

    // 4. Кочки (пуассоновский процесс + гауссова амплитуда).
    //    Импульс живёт, пока bump_remaining_ > 0, и декрементируется по реальному dt.
    if (bump_rate_ > 0.0 && bump_duration_ > 0.0 && bump_magnitude_ > 0.0) {
        if (bump_remaining_ > 0.0) {
            bump_remaining_ -= dt;
        } else {
            if (uniform_(rng_) < bump_rate_ * dt) {
                bump_remaining_ = bump_duration_;
                bump_linear_    = gauss_(rng_) * bump_magnitude_ * 0.5;
                bump_angular_   = gauss_(rng_) * bump_magnitude_;
            }
        }
        if (bump_remaining_ > 0.0) {
            out.linear.x  += bump_linear_;
            out.angular.z += bump_angular_;
        }
    }
}


void PerturbationNode::cmdCallback(const geometry_msgs::msg::Twist &msg)
{
    got_first_cmd_ = true;
    last_cmd_time_ = get_clock()->now();

    if (!enabled_) {
        cmd_pub_->publish(msg);
        return;
    }

    const rclcpp::Time now = get_clock()->now();
    double dt = (now - last_time_).seconds();
    dt = std::clamp(dt, 0.005, 0.5);
    last_time_ = now;

    geometry_msgs::msg::Twist out;
    perturb(msg, out, dt);
    cmd_pub_->publish(out);
}


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PerturbationNode>("perturbation_node");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
