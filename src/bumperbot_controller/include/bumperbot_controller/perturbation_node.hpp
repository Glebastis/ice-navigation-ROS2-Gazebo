#ifndef PERTURBATION_NODE_HPP
#define PERTURBATION_NODE_HPP

#include <random>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/create_timer.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/twist.hpp>


class PerturbationNode : public rclcpp::Node
{
public:
    PerturbationNode(const std::string& name);

private:
    void cmdCallback(const geometry_msgs::msg::Twist &msg);
    void watchdogCallback();
    void perturb(const geometry_msgs::msg::Twist &in,
                 geometry_msgs::msg::Twist &out,
                 double dt);

    // НОВОЕ (п.3): применение параметров без перезапуска узла
    rcl_interfaces::msg::SetParametersResult onParameterUpdate(
        const std::vector<rclcpp::Parameter> &params);
    void updateWatchdogTimer();
    void resetPerturbState();

    // --- Подписка / публикация ---
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    // держим хэндл коллбэка: метод [[nodiscard]] + гарантия времени жизни
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
        param_callback_handle_;

    // --- Параметры ---
    bool   enabled_;
    double cmd_timeout_sec_;   // 0 -> watchdog выключен

    // 1. Гауссов шум на команды
    double linear_noise_std_;
    double angular_noise_std_;

    // 2. Продольное проскальзывание (bias)
    double slip_ratio_;
    double slip_threshold_;

    // 3. Боковой снос через угловое возмущение
    double lateral_slip_gain_;
    double lateral_slip_frequency_;

    // 4. Кочки (пуассоновский процесс)
    double bump_rate_;
    double bump_duration_;
    double bump_magnitude_;

    // --- Состояние ---
    double bump_remaining_;
    double bump_linear_;
    double bump_angular_;
    double lateral_slip_phase_;
    rclcpp::Time last_cmd_time_;
    rclcpp::Time last_time_;
    bool   got_first_cmd_;

    // --- Генераторы случайных чисел ---
    std::mt19937 rng_;
    std::normal_distribution<double> gauss_;
    std::uniform_real_distribution<double> uniform_;

    // --- Вспомогательные методы ---
    void declareAllParameters();
    void loadParameters();
};

#endif // PERTURBATION_NODE_HPP
