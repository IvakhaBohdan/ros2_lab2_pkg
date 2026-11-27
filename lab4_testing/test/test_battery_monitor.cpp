#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <memory>
#include <string>

#include <rtest/create_timer_mock.hpp>
#include <rtest/publisher_mock.hpp>
#include <rtest/service_mock.hpp>
#include <rtest/subscription_mock.hpp>

#include "lab4_testing/battery_monitor.hpp"

using ::testing::_;
using ::testing::NiceMock;

// 4.2.1. Мок-клас для верифікації взаємодії з апаратним рівнем
class MockHardwareLogger : public lab4_testing::IHardwareLogger
{
public:
  MOCK_METHOD(void, logCriticalFault, (const std::string & reason, float voltage), (override));
  MOCK_METHOD(void, setStatusLed, (int color_code), (override));
};

class BatteryMonitorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    mock_logger_ = std::make_shared<NiceMock<MockHardwareLogger>>();
    node_ = std::make_shared<lab4_testing::BatteryMonitorNode>(mock_logger_, opts_);

    voltage_sub_ = rtest::findSubscription<std_msgs::msg::Float32>(node_, "/battery_voltage");
    estop_pub_ = rtest::findPublisher<std_msgs::msg::Bool>(node_, "/emergency_stop");
    reset_srv_ = rtest::findService<std_srvs::srv::Trigger>(node_, "/reset_fault");
    timers_ = rtest::findTimers(node_);

    ASSERT_TRUE(voltage_sub_);
    ASSERT_TRUE(estop_pub_);
    ASSERT_TRUE(reset_srv_);
    ASSERT_EQ(timers_.size(), 1UL);
  }

  rclcpp::NodeOptions opts_;
  std::shared_ptr<NiceMock<MockHardwareLogger>> mock_logger_;
  std::shared_ptr<lab4_testing::BatteryMonitorNode> node_;

  decltype(rtest::findSubscription<std_msgs::msg::Float32>(node_, "")) voltage_sub_;
  decltype(rtest::findPublisher<std_msgs::msg::Bool>(node_, "")) estop_pub_;
  decltype(rtest::findService<std_srvs::srv::Trigger>(node_, "")) reset_srv_;
  decltype(rtest::findTimers(node_)) timers_;

};

// Сценарій 1: Штатний режим роботи (12.4 В)
TEST_F(BatteryMonitorTest, NominalOperationMode)
{
  EXPECT_CALL(*mock_logger_, setStatusLed(lab4_testing::LED_GREEN)).Times(1);
  EXPECT_CALL(*mock_logger_, logCriticalFault(_, _)).Times(0);
  EXPECT_CALL(*estop_pub_, publish(_)).Times(0);

  std_msgs::msg::Float32 msg;
  msg.data = 12.4f;
  voltage_sub_->handle_message(msg);
}

// Сценарій 2: Спрацювання захисту при низькій напрузі (9.8 В)
TEST_F(BatteryMonitorTest, UnderVoltageProtectionTriggers)
{
  std_msgs::msg::Bool expected_estop;
  expected_estop.data = true;

  EXPECT_CALL(*mock_logger_, logCriticalFault("UNDER_VOLTAGE", 9.8f)).Times(1);
  EXPECT_CALL(*mock_logger_, setStatusLed(lab4_testing::LED_RED)).Times(1);
  EXPECT_CALL(*estop_pub_, publish(expected_estop)).Times(1);

  std_msgs::msg::Float32 msg;
  msg.data = 9.8f;
  voltage_sub_->handle_message(msg);
}

// Сценарій 3: Тайм-аут сторожового таймера (Watchdog 1 Гц)
TEST_F(BatteryMonitorTest, WatchdogTimeoutTriggersFault)
{
  std_msgs::msg::Bool expected_estop;
  expected_estop.data = true;

  EXPECT_CALL(*mock_logger_, logCriticalFault("SENSOR_TIMEOUT", 0.0f)).Times(1);
  EXPECT_CALL(*mock_logger_, setStatusLed(lab4_testing::LED_RED)).Times(1);
  EXPECT_CALL(*estop_pub_, publish(expected_estop)).Times(1);

  // Імітуємо 3 тіки таймера 1 Гц без вхідних повідомлень на /battery_voltage
  timers_[0]->execute_callback();
  timers_[0]->execute_callback();
  timers_[0]->execute_callback();
}

// Сценарій 4: Взаємодія через сервіс (/reset_fault)
TEST_F(BatteryMonitorTest, ResetFaultServiceClearsErrorWhenVoltageIsSafe)
{
  // Спочатку переводимо вузол у стан аварії через низьку напругу
  std_msgs::msg::Float32 low_msg;
  low_msg.data = 9.8f;
  voltage_sub_->handle_message(low_msg);

  // Подаємо коректну напругу 12.0 В
  std_msgs::msg::Float32 safe_msg;
  safe_msg.data = 12.0f;
  voltage_sub_->handle_message(safe_msg);

  // Очікуємо успішну відповідь сервісу та повернення індикатора в GREEN
  std_srvs::srv::Trigger::Response expected_response;
  expected_response.success = true;
  expected_response.message = "Fault cleared";

  std_msgs::msg::Bool expected_estop_clear;
  expected_estop_clear.data = false;

  EXPECT_CALL(*mock_logger_, setStatusLed(lab4_testing::LED_GREEN)).Times(1);
  EXPECT_CALL(*estop_pub_, publish(expected_estop_clear)).Times(1);

  auto req_header = std::make_shared<rmw_request_id_t>();
  req_header->sequence_number = 1L;
  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();

  EXPECT_CALL(*reset_srv_, send_response(*req_header, expected_response)).Times(1);

  reset_srv_->handle_request(req_header, request);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
