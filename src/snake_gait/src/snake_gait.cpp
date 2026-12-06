#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

class SnakeGait : public rclcpp::Node
{
public:
  SnakeGait()
  : Node("snake_gait_publisher")
  {
    // Parameters (using explicit floating-point literals for double types)
    this->declare_parameter<double>("beta", 0.0);
    this->declare_parameter<double>("a", 0.25);
    this->declare_parameter<double>("omega", M_PI / 5.0);
    this->declare_parameter<double>("v", 2.0 * M_PI);
    this->declare_parameter<double>("update_rate", 60.0);
    this->declare_parameter<std::string>("controller_topic", "/snake_gait_controller/commands");
    this->declare_parameter<int>("num_joints", 9);

    beta_        = this->get_parameter("beta").as_double();
    amp_         = this->get_parameter("a").as_double();
    omega_       = this->get_parameter("omega").as_double();
    v_           = this->get_parameter("v").as_double();
    update_rate_ = this->get_parameter("update_rate").as_double();
    topic_       = this->get_parameter("controller_topic").as_string();
    num_joints_  = this->get_parameter("num_joints").as_int();

    if (num_joints_ < 0) {
      RCLCPP_WARN(this->get_logger(), "num_joints cannot be negative; defaulting to 0.");
      num_joints_ = 0;
    }

    if (update_rate_ < 1.0) {
      RCLCPP_WARN(this->get_logger(), "update_rate < 1 Hz; defaulting to 60 Hz.");
      update_rate_ = 60.0;
    }

    publisher_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(topic_, 10);

    // Timer — ROS 2 Humble requires passing the node pointer (this) to rclcpp::create_timer
    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / update_rate_));
    
    timer_ = rclcpp::create_timer(
      this, this->get_clock(), period, std::bind(&SnakeGait::timer_callback, this));
  }

private:
  void timer_callback()
  {
    if (!start_.has_value()) {
      start_ = this->get_clock()->now();
    }

    auto msg = std_msgs::msg::Float64MultiArray();
    msg.data.resize(static_cast<size_t>(num_joints_), 0.0);

    double t = (this->get_clock()->now() - start_.value()).seconds();
    for (int i = 0; i < num_joints_; ++i) {
      msg.data[static_cast<size_t>(i)] = beta_ + amp_ * std::sin(omega_ * i - v_ * t);
    }

    publisher_->publish(msg);
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_;
  std::optional<rclcpp::Time> start_;

  double beta_;
  double amp_;
  double omega_;
  double v_;
  double update_rate_;
  std::string topic_;
  int num_joints_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SnakeGait>());
  rclcpp::shutdown();
  return 0;
}