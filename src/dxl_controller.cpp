#include "rclcpp/rclcpp.hpp"
#include "cango_msgs/msg/robot_control.hpp"

#include <string>

class DxlController : public rclcpp::Node
{
public:
  DxlController() : Node("dxl_controller")
  {
    declare_parameter<std::string>("input_topic", "/cango_control");
    declare_parameter<std::string>("output_topic", "/cango_control_out");

    input_topic_ = get_parameter("input_topic").as_string();
    output_topic_ = get_parameter("output_topic").as_string();

    sub_ = create_subscription<cango_msgs::msg::RobotControl>(
      input_topic_,
      10,
      std::bind(&DxlController::controlCallback, this, std::placeholders::_1)
    );

    pub_ = create_publisher<cango_msgs::msg::RobotControl>(
      output_topic_,
      10
    );

    RCLCPP_INFO(get_logger(), "dxl_controller started");
  }

private:
  void controlCallback(const cango_msgs::msg::RobotControl::SharedPtr msg)
  {
    auto out = *msg;
    pub_->publish(out);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "pass through | mode: %.1f | robot_angle: %.3f rad",
      out.mode,
      out.robot_angle
    );
  }

  std::string input_topic_;
  std::string output_topic_;

  rclcpp::Subscription<cango_msgs::msg::RobotControl>::SharedPtr sub_;
  rclcpp::Publisher<cango_msgs::msg::RobotControl>::SharedPtr pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DxlController>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}