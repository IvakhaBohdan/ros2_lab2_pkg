#include "lab4_testing/battery_monitor.hpp"
#include <chrono>

using namespace std::chrono_literals;

namespace lab4_testing
{

BatteryMonitorNode::BatteryMonitorNode(
  std::shared_ptr<IHardwareLogger> hw_logger,
  const rclcpp::NodeOptions & options)
: Node("battery_monitor_node", options),
  hw_logger_(std::move(hw_logger))
{
  estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/emergency_stop", 10);

  voltage_sub_ = this->create_subscription<std_msgs::msg::Float32>(
    "/battery_voltage", 10,
    std::bind(&BatteryMonitorNode::voltage_callback, this, std::placeholders::_1));

  watchdog_timer_ = this->create_wall_timer(
    1000ms, std::bind(&BatteryMonitorNode::watchdog_callback, this));

  reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "reset_fault",
    std::bind(
      &BatteryMonitorNode::reset_fault_callback, this,
      std::placeholders::_1, std::placeholders::_2));
}

void BatteryMonitorNode::voltage_callback(const std_msgs::msg::Float32::SharedPtr msg)
{
  last_voltage_ = msg->data;
  has_received_voltage_ = true;
  ticks_since_last_msg_ = 0;

  if (msg->data < kMinSafeVoltage) {
    if (!in_fault_state_) {
      in_fault_state_ = true;
      hw_logger_->logCriticalFault("UNDER_VOLTAGE", msg->data);
      hw_logger_->setStatusLed(LED_RED);

      std_msgs::msg::Bool estop_msg;
      estop_msg.data = true;
      estop_pub_->publish(estop_msg);
    }
  } else {
    if (!in_fault_state_) {
      hw_logger_->setStatusLed(LED_GREEN);
    }
  }
}

void BatteryMonitorNode::watchdog_callback()
{
  ticks_since_last_msg_++;
  if (ticks_since_last_msg_ > kTimeoutTicks && !in_fault_state_) {
    in_fault_state_ = true;
    hw_logger_->logCriticalFault("SENSOR_TIMEOUT", 0.0f);
    hw_logger_->setStatusLed(LED_RED);

    std_msgs::msg::Bool estop_msg;
    estop_msg.data = true;
    estop_pub_->publish(estop_msg);
  }
}

void BatteryMonitorNode::reset_fault_callback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (has_received_voltage_ && last_voltage_ >= kMinSafeVoltage) {
    in_fault_state_ = false;
    hw_logger_->setStatusLed(LED_GREEN);

    std_msgs::msg::Bool estop_msg;
    estop_msg.data = false;
    estop_pub_->publish(estop_msg);

    response->success = true;
    response->message = "Fault cleared";
  } else {
    response->success = false;
    response->message = "Cannot reset fault: voltage unsafe or missing";
  }
}

}  // namespace lab4_testing
