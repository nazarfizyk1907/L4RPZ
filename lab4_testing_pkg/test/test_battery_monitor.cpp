#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "lab4_testing_pkg/battery_monitor_node.hpp"

using lab4_testing_pkg::BatteryMonitorNode;
using lab4_testing_pkg::IHardwareLogger;
using lab4_testing_pkg::LedColor;
using ::testing::_;
using ::testing::Field;
using ::testing::StrictMock;

// Завдання 4.2.1: Mock-об'єкт для верифікації взаємодії з апаратним рівнем
class MockHardwareLogger : public IHardwareLogger
{
public:
  MOCK_METHOD(void, logCriticalFault, (const std::string & reason, float voltage), (override));
  MOCK_METHOD(void, setStatusLed, (int color_code), (override));
};

// Фікстура для детермінованого тестування вузла через rtest
class BatteryMonitorRtestFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    hw_logger_mock_ = std::make_shared<StrictMock<MockHardwareLogger>>();
    node_ = std::make_shared<BatteryMonitorNode>(hw_logger_mock_);
  }

  void TearDown() override
  {
    node_.reset();
    hw_logger_mock_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void sendBatteryVoltage(float voltage)
  {
    auto sub = rtest::findSubscription<std_msgs::msg::Float32>(node_, "/battery_voltage");
    ASSERT_NE(sub, nullptr);

    auto msg = std::make_shared<std_msgs::msg::Float32>();
    msg->data = voltage;
    std::shared_ptr<void> void_msg = msg;
    rclcpp::MessageInfo msg_info;
    sub->handle_message(void_msg, msg_info);
  }

  std::shared_ptr<StrictMock<MockHardwareLogger>> hw_logger_mock_;
  std::shared_ptr<BatteryMonitorNode> node_;
};

// Сценарій 1: Штатний режим роботи (12.4 В)
TEST_F(BatteryMonitorRtestFixture, NormalOperationSetsGreenLedAndNoEmergencyStop)
{
  auto emergency_pub_mock = rtest::findPublisher<std_msgs::msg::Bool>(node_, "/emergency_stop");
  ASSERT_NE(emergency_pub_mock, nullptr);

  EXPECT_CALL(*hw_logger_mock_, setStatusLed(LedColor::GREEN)).Times(1);
  EXPECT_CALL(*emergency_pub_mock, publish(_)).Times(0);

  sendBatteryVoltage(12.4f);
  EXPECT_FALSE(node_->isInFault());
}

// Сценарій 2: Спрацювання захисту при низькій напрузі (9.8 В)
TEST_F(BatteryMonitorRtestFixture, UnderVoltageLogsFaultAndTriggersEmergencyStop)
{
  auto emergency_pub_mock = rtest::findPublisher<std_msgs::msg::Bool>(node_, "/emergency_stop");
  ASSERT_NE(emergency_pub_mock, nullptr);

  EXPECT_CALL(*hw_logger_mock_, logCriticalFault("UNDER_VOLTAGE", 9.8f)).Times(1);
  EXPECT_CALL(*hw_logger_mock_, setStatusLed(LedColor::RED)).Times(1);
  EXPECT_CALL(*emergency_pub_mock, publish(Field(&std_msgs::msg::Bool::data, true))).Times(1);

  sendBatteryVoltage(9.8f);
  EXPECT_TRUE(node_->isInFault());
}

// Сценарій 3: Тайм-аут сторожового таймера (Watchdog 1 Гц)
TEST_F(BatteryMonitorRtestFixture, WatchdogTimeoutTriggersSensorTimeoutFault)
{
  auto emergency_pub_mock = rtest::findPublisher<std_msgs::msg::Bool>(node_, "/emergency_stop");
  ASSERT_NE(emergency_pub_mock, nullptr);

  auto timers = rtest::findTimers(node_);
  ASSERT_EQ(timers.size(), 1u);

  EXPECT_CALL(*hw_logger_mock_, logCriticalFault("SENSOR_TIMEOUT", 0.0f)).Times(1);
  EXPECT_CALL(*hw_logger_mock_, setStatusLed(LedColor::RED)).Times(1);
  EXPECT_CALL(*emergency_pub_mock, publish(Field(&std_msgs::msg::Bool::data, true))).Times(1);

  // Імітуємо 3 тіки таймера 1 Гц за відсутності повідомлень у /battery_voltage
  for (int i = 0; i < BatteryMonitorNode::kWatchdogMaxTicks; ++i) {
    timers[0]->execute_callback(nullptr);
  }

  EXPECT_TRUE(node_->isInFault());
}

// Сценарій 4: Взаємодія через сервіс /reset_fault після відновлення напруги
TEST_F(BatteryMonitorRtestFixture, ResetFaultServiceRestoresGreenLedWhenVoltageIsNormal)
{
  auto emergency_pub_mock = rtest::findPublisher<std_msgs::msg::Bool>(node_, "/emergency_stop");
  ASSERT_NE(emergency_pub_mock, nullptr);

  // 1. Спочатку переводимо вузол у стан аварії (9.8 В)
  EXPECT_CALL(*hw_logger_mock_, logCriticalFault("UNDER_VOLTAGE", 9.8f)).Times(1);
  EXPECT_CALL(*hw_logger_mock_, setStatusLed(LedColor::RED)).Times(1);
  EXPECT_CALL(*emergency_pub_mock, publish(Field(&std_msgs::msg::Bool::data, true))).Times(1);
  sendBatteryVoltage(9.8f);
  ASSERT_TRUE(node_->isInFault());

  // 2. Подаємо нормальну напругу 12.0 В та викликаємо сервіс /reset_fault через rtest
  sendBatteryVoltage(12.0f);

  auto reset_srv_mock = rtest::findService<std_srvs::srv::Trigger>(node_, "/reset_fault");
  ASSERT_NE(reset_srv_mock, nullptr);

  EXPECT_CALL(*hw_logger_mock_, setStatusLed(LedColor::GREEN)).Times(1);
  EXPECT_CALL(
    *reset_srv_mock,
    send_response(_, Field(&std_srvs::srv::Trigger::Response::success, true)))
    .Times(1);

  auto req_header = std::make_shared<rmw_request_id_t>();
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  reset_srv_mock->handle_request(req_header, req);

  EXPECT_FALSE(node_->isInFault());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
