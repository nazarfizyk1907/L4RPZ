#ifndef LAB4_TESTING_PKG__BATTERY_MONITOR_NODE_HPP_
#define LAB4_TESTING_PKG__BATTERY_MONITOR_NODE_HPP_

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace lab4_testing_pkg
{

enum LedColor : int
{
  OFF = 0,
  GREEN = 1,
  YELLOW = 2,
  RED = 3
};

class IHardwareLogger
{
public:
  virtual ~IHardwareLogger() = default;
  virtual void logCriticalFault(const std::string & reason, float voltage) = 0;
  virtual void setStatusLed(int color_code) = 0;
};

class BatteryMonitorNode : public rclcpp::Node
{
public:
  static constexpr float kMinSafeVoltage = 10.5f;
  static constexpr int kWatchdogMaxTicks = 3;

  explicit BatteryMonitorNode(std::shared_ptr<IHardwareLogger> hw_logger)
  : Node("battery_monitor_node"),
    hw_logger_(std::move(hw_logger)),
    in_fault_(false),
    last_voltage_(0.0f),
    ticks_since_last_msg_(0)
  {
    emergency_pub_ = this->create_publisher<std_msgs::msg::Bool>("/emergency_stop", 10);

    voltage_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "/battery_voltage", 10,
      [this](const std_msgs::msg::Float32::SharedPtr msg) {
        this->onVoltageReceived(msg->data);
      });

    watchdog_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      [this]() {
        this->onWatchdogTimer();
      });

    reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/reset_fault",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        this->onResetFault(response);
      });
  }

  bool isInFault() const { return in_fault_; }

private:
  void onVoltageReceived(float voltage)
  {
    last_voltage_ = voltage;
    ticks_since_last_msg_ = 0;

    if (in_fault_) {
      // У стані аварії фіксуємо свіже значення напруги, але чекаємо виклику /reset_fault
      return;
    }

    if (voltage < kMinSafeVoltage) {
      triggerFault("UNDER_VOLTAGE", voltage);
    } else {
      hw_logger_->setStatusLed(LedColor::GREEN);
    }
  }

  void onWatchdogTimer()
  {
    ticks_since_last_msg_++;
    if (!in_fault_ && ticks_since_last_msg_ >= kWatchdogMaxTicks) {
      triggerFault("SENSOR_TIMEOUT", 0.0f);
    }
  }

  void onResetFault(std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    if (in_fault_ && last_voltage_ >= kMinSafeVoltage && ticks_since_last_msg_ < kWatchdogMaxTicks) {
      in_fault_ = false;
      hw_logger_->setStatusLed(LedColor::GREEN);
      response->success = true;
      response->message = "Fault cleared successfully";
    } else {
      response->success = false;
      response->message = "Cannot reset fault: voltage is low or sensor data is stale";
    }
  }

  void triggerFault(const std::string & reason, float voltage)
  {
    in_fault_ = true;
    hw_logger_->logCriticalFault(reason, voltage);
    hw_logger_->setStatusLed(LedColor::RED);

    std_msgs::msg::Bool stop_msg;
    stop_msg.data = true;
    emergency_pub_->publish(stop_msg);
  }

  std::shared_ptr<IHardwareLogger> hw_logger_;
  bool in_fault_;
  float last_voltage_;
  int ticks_since_last_msg_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr voltage_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
};

}  // namespace lab4_testing_pkg

#endif  // LAB4_TESTING_PKG__BATTERY_MONITOR_NODE_HPP_
