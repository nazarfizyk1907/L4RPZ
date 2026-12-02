#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include "lab4_testing_pkg/low_pass_filter_node.hpp"

using lab4_testing_pkg::LowPassFilter;
using lab4_testing_pkg::LowPassFilterNode;

// 1. Базові модульні тести TEST()
TEST(LowPassFilterBasicTest, SmoothsManipulatorOscillations)
{
  LowPassFilter filter(0.5);
  // Імітація залишкових автоколивань суглоба навколо цілі 0.05 рад
  std::vector<double> raw_oscillations = {0.08, 0.04, 0.06};
  std::vector<double> filtered = filter.filterBatch(raw_oscillations);

  ASSERT_EQ(filtered.size(), 3u);
  EXPECT_NEAR(filtered[0], 0.08, 1e-5);
  EXPECT_NEAR(filtered[1], 0.06, 1e-5);  // 0.5 * 0.04 + 0.5 * 0.08 = 0.06
  EXPECT_NEAR(filtered[2], 0.06, 1e-5);  // 0.5 * 0.06 + 0.5 * 0.06 = 0.06
}

TEST(LowPassFilterBasicTest, ThrowsOnInvalidAlphaParameter)
{
  EXPECT_THROW(LowPassFilter(0.0), std::invalid_argument);
  EXPECT_THROW(LowPassFilter(-0.2), std::invalid_argument);
  EXPECT_THROW(LowPassFilter(1.5), std::invalid_argument);
}

// 2. Тестова фікстура TEST_F() для перевірки ROS 2 вузла та публікації в топік
class LowPassFilterNodeFixture : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    filter_node_ = std::make_shared<LowPassFilterNode>(0.5);
    tester_node_ = std::make_shared<rclcpp::Node>("test_harness_node");

    pub_ = tester_node_->create_publisher<std_msgs::msg::Float64>("/joint_raw_position", 10);
    sub_ = tester_node_->create_subscription<std_msgs::msg::Float64>(
      "/joint_filtered_position", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        received_filtered_.push_back(msg->data);
      });
  }

  void TearDown() override
  {
    sub_.reset();
    pub_.reset();
    tester_node_.reset();
    filter_node_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  std::shared_ptr<LowPassFilterNode> filter_node_;
  std::shared_ptr<rclcpp::Node> tester_node_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
  std::vector<double> received_filtered_;
};

TEST_F(LowPassFilterNodeFixture, PublishesFilteredPositionToTopic)
{
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(filter_node_);
  executor.add_node(tester_node_);

  // Очікуємо встановлення з'єднання між publisher та subscriber
  for (int i = 0; i < 10 && pub_->get_subscription_count() == 0; ++i) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(pub_->get_subscription_count(), 0u);

  std_msgs::msg::Float64 msg1;
  msg1.data = 0.08;
  pub_->publish(msg1);

  std_msgs::msg::Float64 msg2;
  msg2.data = 0.04;
  pub_->publish(msg2);

  for (int i = 0; i < 20 && received_filtered_.size() < 2; ++i) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  ASSERT_EQ(received_filtered_.size(), 2u);
  EXPECT_NEAR(received_filtered_[0], 0.08, 1e-5);
  EXPECT_NEAR(received_filtered_[1], 0.06, 1e-5);
}

// 3. Аварійні тести EXPECT_DEATH() для порожнього та NaN масиву
TEST(LowPassFilterDeathTest, TerminatesOnEmptyArrayOrNaN)
{
  ::testing::FLAGS_gtest_death_test_style = "threadsafe";
  LowPassFilter filter(0.5);

  std::vector<double> empty_samples;
  EXPECT_DEATH(filter.filterBatch(empty_samples), "Empty array");

  double nan_value = std::nan("");
  EXPECT_DEATH(filter.filterSample(nan_value), "NaN or Inf input");
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
