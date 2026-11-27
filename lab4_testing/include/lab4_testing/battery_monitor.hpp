#ifndef LAB4_TESTING__BATTERY_MONITOR_HPP_
#define LAB4_TESTING__BATTERY_MONITOR_HPP_

#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace lab4_testing
{

enum LedColor : int
{
  LED_GREEN = 1,
  LED_RED = 2
};

// Абстрактний інтерфейс обладнання (нижче рівня ROS 2)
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
  explicit BatteryMonitorNode(
    std::shared_ptr<IHardwareLogger> hw_logger,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void voltage_callback(const std_msgs::msg::Float32::SharedPtr msg);
  void watchdog_callback();
  void reset_fault_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  std::shared_ptr<IHardwareLogger> hw_logger_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr voltage_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;

  float last_voltage_{0.0f};
  bool has_received_voltage_{false};
  int ticks_since_last_msg_{0};
  bool in_fault_state_{false};

  static constexpr float kMinSafeVoltage = 10.5f;
  static constexpr int kTimeoutTicks = 2;
};

}  // namespace lab4_testing

#endif  // LAB4_TESTING__BATTERY_MONITOR_HPP_

