#include <gtest/gtest.h>
#include <chrono>
#include <limits>
#include <memory>
#include <vector>

#include "lab4_testing/low_pass_filter.hpp"

using namespace std::chrono_literals;

// 1. Базові модульні тести TEST() для математичного класу LowPassFilter
TEST(LowPassFilterBasicTest, SmoothingCalculation)
{
  lab4_testing::LowPassFilter filter(0.5);

  // Перший вимір ініціалізує початковий стан фільтра
  auto res1 = filter.filter({10.0, 20.0});
  ASSERT_EQ(res1.size(), 2u);
  EXPECT_DOUBLE_EQ(res1[0], 10.0);
  EXPECT_DOUBLE_EQ(res1[1], 20.0);

  // Другий вимір: y = 0.5 * x + 0.5 * y_prev
  auto res2 = filter.filter({20.0, 10.0});
  EXPECT_NEAR(res2[0], 15.0, 1e-6);
  EXPECT_NEAR(res2[1], 15.0, 1e-6);
}

TEST(LowPassFilterBasicTest, InvalidAlphaThrowsException)
{
  EXPECT_THROW(lab4_testing::LowPassFilter(0.0), std::invalid_argument);
  EXPECT_THROW(lab4_testing::LowPassFilter(-0.2), std::invalid_argument);
  EXPECT_THROW(lab4_testing::LowPassFilter(1.5), std::invalid_argument);
}

// 2. Аварійні тести (Death Tests) для перевірки критичних assert()
TEST(LowPassFilterDeathTest, EmptyArrayTriggersAbort)
{
  lab4_testing::LowPassFilter filter(0.5);
  std::vector<double> empty_vec;
  EXPECT_DEATH(filter.filter(empty_vec), "Input array must not be empty");
}

TEST(LowPassFilterDeathTest, NanValueTriggersAbort)
{
  lab4_testing::LowPassFilter filter(0.5);
  double nan_val = std::numeric_limits<double>::quiet_NaN();
  std::vector<double> vec_with_nan = {1.0, nan_val, 3.0};
  EXPECT_DEATH(filter.filter(vec_with_nan), "Input array contains NaN");
}

// 3. Тестова фікстура TEST_F() для перевірки ROS 2 вузла FilterNode
class FilterNodeFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    filter_node_ = std::make_shared<lab4_testing::FilterNode>(0.5);
    helper_node_ = std::make_shared<rclcpp::Node>("test_helper_node");

    test_pub_ = helper_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/raw_joint_data", 10);

    received_msg_ = nullptr;
    test_sub_ = helper_node_->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/filtered_joint_data", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        received_msg_ = msg;
      });
  }

  void TearDown() override
  {
    test_sub_.reset();
    test_pub_.reset();
    helper_node_.reset();
    filter_node_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  std::shared_ptr<lab4_testing::FilterNode> filter_node_;
  std::shared_ptr<rclcpp::Node> helper_node_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr test_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr test_sub_;
  std_msgs::msg::Float64MultiArray::SharedPtr received_msg_;
};

TEST_F(FilterNodeFixture, PublishesFilteredTopicData)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(filter_node_);
  executor.add_node(helper_node_);

  // Публікуємо перший пакет (ініціалізація: [10.0, 20.0])
  std_msgs::msg::Float64MultiArray msg1;
  msg1.data = {10.0, 20.0};
  test_pub_->publish(msg1);

  auto start = std::chrono::steady_clock::now();
  while (!received_msg_ && (std::chrono::steady_clock::now() - start) < 2s) {
    executor.spin_some(10ms);
  }
  ASSERT_NE(received_msg_, nullptr);
  ASSERT_EQ(received_msg_->data.size(), 2u);
  EXPECT_DOUBLE_EQ(received_msg_->data[0], 10.0);
  EXPECT_DOUBLE_EQ(received_msg_->data[1], 20.0);

  // Публікуємо другий пакет зі стрибком ([20.0, 10.0]) -> очікуємо згладжені [15.0, 15.0]
  received_msg_ = nullptr;
  std_msgs::msg::Float64MultiArray msg2;
  msg2.data = {20.0, 10.0};
  test_pub_->publish(msg2);

  start = std::chrono::steady_clock::now();
  while (!received_msg_ && (std::chrono::steady_clock::now() - start) < 2s) {
    executor.spin_some(10ms);
  }
  ASSERT_NE(received_msg_, nullptr);
  EXPECT_NEAR(received_msg_->data[0], 15.0, 1e-6);
  EXPECT_NEAR(received_msg_->data[1], 15.0, 1e-6);
}
