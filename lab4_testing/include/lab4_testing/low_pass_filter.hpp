#ifndef LAB4_TESTING__LOW_PASS_FILTER_HPP_
#define LAB4_TESTING__LOW_PASS_FILTER_HPP_

#include <cassert>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace lab4_testing
{

class LowPassFilter
{
public:
  explicit LowPassFilter(double alpha)
  : alpha_(alpha), initialized_(false)
  {
    if (alpha <= 0.0 || alpha > 1.0 || std::isnan(alpha)) {
      throw std::invalid_argument("Alpha must be in range (0, 1]");
    }
  }

  std::vector<double> filter(const std::vector<double> & input)
  {
    // Критичні перевірки для Death-тестів (викликають SIGABRT через assert)
    assert(!input.empty() && "Input array must not be empty");
    for (double val : input) {
      assert(!std::isnan(val) && "Input array contains NaN");
    }

    if (!initialized_) {
      prev_output_ = input;
      initialized_ = true;
      return prev_output_;
    }

    assert(input.size() == prev_output_.size() && "Input size mismatch");

    std::vector<double> output(input.size());
    for (size_t i = 0; i < input.size(); ++i) {
      output[i] = alpha_ * input[i] + (1.0 - alpha_) * prev_output_[i];
    }
    prev_output_ = output;
    return output;
  }

  void reset()
  {
    initialized_ = false;
    prev_output_.clear();
  }

private:
  double alpha_;
  bool initialized_;
  std::vector<double> prev_output_;
};

class FilterNode : public rclcpp::Node
{
public:
  explicit FilterNode(double alpha = 0.3)
  : Node("low_pass_filter_node"), filter_(alpha)
  {
    pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/filtered_joint_data", 10);
    sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/raw_joint_data", 10,
      std::bind(&FilterNode::topic_callback, this, std::placeholders::_1));
  }

private:
  void topic_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    auto filtered = filter_.filter(msg->data);
    std_msgs::msg::Float64MultiArray out_msg;
    out_msg.data = filtered;
    pub_->publish(out_msg);
  }

  LowPassFilter filter_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;
};

}  // namespace lab4_testing

#endif  // LAB4_TESTING__LOW_PASS_FILTER_HPP_
