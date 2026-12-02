#ifndef LAB4_TESTING_PKG__LOW_PASS_FILTER_NODE_HPP_
#define LAB4_TESTING_PKG__LOW_PASS_FILTER_NODE_HPP_

#include <cassert>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace lab4_testing_pkg
{

class LowPassFilter
{
public:
  explicit LowPassFilter(double alpha)
  : alpha_(alpha), state_(0.0), initialized_(false)
  {
    if (alpha_ <= 0.0 || alpha_ > 1.0) {
      throw std::invalid_argument("Коефіцієнт згладжування alpha має бути в межах (0, 1]");
    }
  }

  double filterSample(double input)
  {
    if (std::isnan(input) || std::isinf(input)) {
      std::cerr << "CRITICAL ERROR: NaN or Inf input detected in LowPassFilter!" << std::endl;
      assert(false && "Input sample cannot be NaN");
      std::abort();
    }

    if (!initialized_) {
      state_ = input;
      initialized_ = true;
    } else {
      state_ = alpha_ * input + (1.0 - alpha_) * state_;
    }
    return state_;
  }

  std::vector<double> filterBatch(const std::vector<double> & samples)
  {
    if (samples.empty()) {
      std::cerr << "CRITICAL ERROR: Empty array passed to LowPassFilter!" << std::endl;
      assert(false && "Input array cannot be empty");
      std::abort();
    }

    std::vector<double> result;
    result.reserve(samples.size());
    for (double s : samples) {
      result.push_back(filterSample(s));
    }
    return result;
  }

  void reset()
  {
    initialized_ = false;
    state_ = 0.0;
  }

private:
  double alpha_;
  double state_;
  bool initialized_;
};

class LowPassFilterNode : public rclcpp::Node
{
public:
  explicit LowPassFilterNode(double alpha = 0.5)
  : Node("low_pass_filter_node"), filter_(alpha)
  {
    pub_ = this->create_publisher<std_msgs::msg::Float64>("/joint_filtered_position", 10);
    sub_ = this->create_subscription<std_msgs::msg::Float64>(
      "/joint_raw_position", 10,
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        double filtered = filter_.filterSample(msg->data);
        std_msgs::msg::Float64 out_msg;
        out_msg.data = filtered;
        pub_->publish(out_msg);
      });
  }

private:
  LowPassFilter filter_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
};

}  // namespace lab4_testing_pkg

#endif  // LAB4_TESTING_PKG__LOW_PASS_FILTER_NODE_HPP_
