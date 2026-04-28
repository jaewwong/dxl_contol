#include "rclcpp/rclcpp.hpp"
#include "cango_msgs/msg/robot_control.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"

#include <cmath>
#include <algorithm>

class ControlLogicNode : public rclcpp::Node
{
public:
  ControlLogicNode() : Node("control_logic_node")
  {
    declare_parameter<double>("angle_min_mode0", 130.0);
    declare_parameter<double>("angle_max_mode0", 150.0);

    declare_parameter<double>("angle_min_mode1", 160.0);
    declare_parameter<double>("angle_max_mode1", 180.0);

    declare_parameter<int>("current_mode0", 25);
    declare_parameter<int>("current_mode1", 200);

    declare_parameter<double>("goal_position_mode0", 140.0);
    declare_parameter<double>("goal_position_mode1", 170.0);

    declare_parameter<double>("mode_change_time_sec", 3.0);
    declare_parameter<double>("zero_linear_duration_sec", 3.0);

    // robot_up toggle range
    declare_parameter<double>("robot_up_min_angle", 150.0);
    declare_parameter<double>("robot_up_max_angle", 160.0);
    declare_parameter<double>("robot_up_hold_time_sec", 1.0);

    sub_cmd_ = create_subscription<cango_msgs::msg::RobotControl>(
      "/cango_control_out",
      10,
      std::bind(&ControlLogicNode::cmdCallback, this, std::placeholders::_1)
    );

    sub_angle_ = create_subscription<std_msgs::msg::Float64>(
      "/dxl/present_angle",
      10,
      std::bind(&ControlLogicNode::angleCallback, this, std::placeholders::_1)
    );

    pub_current_ = create_publisher<std_msgs::msg::Int32>(
      "/dxl/goal_current", 10);

    pub_position_ = create_publisher<std_msgs::msg::Float64>(
      "/dxl/goal_position", 10);

    pub_final_cmd_ = create_publisher<cango_msgs::msg::RobotControl>(
      "/cango_control_final", 10);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&ControlLogicNode::controlLoop, this)
    );

    RCLCPP_INFO(get_logger(), "Control Logic Node started");
  }

private:

  void cmdCallback(const cango_msgs::msg::RobotControl::SharedPtr msg)
  {
    latest_cmd_ = *msg;
    has_cmd_ = true;

    float input_mode = msg->mode;

    if (!has_prev_input_mode_ ||
        std::abs(input_mode - effective_mode_) > 0.001f)
    {
      effective_mode_ = input_mode;
      prev_input_mode_ = input_mode;
      has_prev_input_mode_ = true;

      condition_active_ = false;

      if (std::abs(effective_mode_ - 1.0f) < 0.001f) {
        zero_linear_active_ = false;
      }

      RCLCPP_INFO(
        get_logger(),
        "External mode command accepted. effective_mode = %.1f",
        effective_mode_
      );
    }
  }

  void angleCallback(const std_msgs::msg::Float64::SharedPtr msg)
  {
    present_angle_ = msg->data;
    has_angle_ = true;
  }

  double inverseNormalizeAngle(double angle, double angle_min, double angle_max)
  {
    if (std::abs(angle_max - angle_min) < 0.0001) {
      return 0.0;
    }

    double value = (angle_max - angle) / (angle_max - angle_min);
    return std::clamp(value, 0.0, 1.0);
  }

  void checkAutoModeChange()
  {
    if (std::abs(effective_mode_ - 1.0f) > 0.001f) {
      condition_active_ = false;
      return;
    }

    double angle_min = get_parameter("angle_min_mode1").as_double();
    double angle_max = get_parameter("angle_max_mode1").as_double();
    double mode_change_time = get_parameter("mode_change_time_sec").as_double();

    bool in_range =
      present_angle_ >= angle_min &&
      present_angle_ <= angle_max;

    if (in_range)
    {
      if (!condition_active_)
      {
        condition_active_ = true;
        condition_start_time_ = now();

        RCLCPP_INFO(
          get_logger(),
          "mode 1 angle in range [%.2f ~ %.2f]. Timer started.",
          angle_min,
          angle_max
        );
      }
      else
      {
        double elapsed = (now() - condition_start_time_).seconds();

        if (elapsed >= mode_change_time)
        {
          effective_mode_ = 0.0f;
          condition_active_ = false;

          zero_linear_active_ = true;
          zero_linear_start_time_ = now();

          RCLCPP_WARN(
            get_logger(),
            "Angle stayed in mode1 range for %.2f sec. Mode changed to 0. linear forced to 0.",
            mode_change_time
          );
        }
      }
    }
    else
    {
      condition_active_ = false;
    }
  }

 void updateRobotUp()
{
  double min_angle = get_parameter("robot_up_min_angle").as_double();
  double max_angle = get_parameter("robot_up_max_angle").as_double();
  double hold_time = get_parameter("robot_up_hold_time_sec").as_double();

  bool in_range =
    present_angle_ >= min_angle &&
    present_angle_ <= max_angle;

  if (in_range)
  {
    if (!robot_up_condition_active_)
    {
      robot_up_condition_active_ = true;
      robot_up_condition_start_time_ = now();

      RCLCPP_INFO(
        get_logger(),
        "robot_up range entered. Timer started. angle: %.2f",
        present_angle_
      );
    }
    else
    {
      double elapsed = (now() - robot_up_condition_start_time_).seconds();

      if (elapsed >= hold_time && !robot_up_triggered_)
      {
        robot_up_state_ = !robot_up_state_;
        robot_up_triggered_ = true;

        RCLCPP_WARN(
          get_logger(),
          "robot_up toggled -> %d | angle: %.2f | hold: %.2f sec",
          robot_up_state_,
          present_angle_,
          hold_time
        );
      }
    }
  }
  else
  {
    robot_up_condition_active_ = false;
    robot_up_triggered_ = false;
  }
}

  double calculateLinearSpeed(double angle_min, double angle_max)
  {
    double linear_value = 0.0;

    if (std::abs(effective_mode_ - 0.0f) < 0.001f)
    {
      linear_value = inverseNormalizeAngle(
        present_angle_,
        angle_min,
        angle_max
      );
    }

    if (zero_linear_active_)
    {
      double zero_duration =
        get_parameter("zero_linear_duration_sec").as_double();

      double elapsed = (now() - zero_linear_start_time_).seconds();

      if (elapsed <= zero_duration) {
        linear_value = 0.0;
      } else {
        zero_linear_active_ = false;
      }
    }

    return linear_value;
  }

  void controlLoop()
  {
    if (!has_angle_) {
      return;
    }

    checkAutoModeChange();
    updateRobotUp();

    double angle_min;
    double angle_max;
    int goal_current;
    double goal_position;

    if (std::abs(effective_mode_ - 1.0f) < 0.001f)
    {
      angle_min = get_parameter("angle_min_mode1").as_double();
      angle_max = get_parameter("angle_max_mode1").as_double();

      goal_current = get_parameter("current_mode1").as_int();
      goal_position = get_parameter("goal_position_mode1").as_double();
    }
    else
    {
      angle_min = get_parameter("angle_min_mode0").as_double();
      angle_max = get_parameter("angle_max_mode0").as_double();

      goal_current = get_parameter("current_mode0").as_int();
      goal_position = get_parameter("goal_position_mode0").as_double();
    }

    double linear_value = calculateLinearSpeed(angle_min, angle_max);

    std_msgs::msg::Int32 current_msg;
    current_msg.data = goal_current;
    pub_current_->publish(current_msg);

    std_msgs::msg::Float64 pos_msg;
    pos_msg.data = goal_position;
    pub_position_->publish(pos_msg);

    cango_msgs::msg::RobotControl out;

    if (has_cmd_) {
      out = latest_cmd_;
    }

    out.mode = effective_mode_;

    if (std::abs(effective_mode_ - 0.0f) < 0.001f)
    {

      out.linear_speed = static_cast<float>(linear_value);
      out.side_speed = 0.0f;
      out.ang_speed = 0.0f;
      out.robot_angle = 0.0f;
    }
    else
    {
      // mode 1: joystick 값 유지
      // linear_speed, side_speed, ang_speed는 latest_cmd_ 값 그대로 사용
    }

    out.robot_up = robot_up_state_;


    pub_final_cmd_->publish(out);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "mode: %.1f | present: %.2f | range:[%.2f ~ %.2f] | linear: %.3f | side: %.3f | ang: %.3f | robot_up:%d | goal_position: %.2f | current: %d | condition:%d | zero_linear:%d",
      effective_mode_,
      present_angle_,
      angle_min,
      angle_max,
      out.linear_speed,
      out.side_speed,
      out.ang_speed,
      out.robot_up,
      goal_position,
      goal_current,
      condition_active_,
      zero_linear_active_
    );
  }

  bool has_cmd_ = false;
  bool has_angle_ = false;

  bool has_prev_input_mode_ = false;
  float prev_input_mode_ = 0.0f;
  float effective_mode_ = 0.0f;

  bool condition_active_ = false;
  rclcpp::Time condition_start_time_;

  bool zero_linear_active_ = false;
  rclcpp::Time zero_linear_start_time_;

 bool robot_up_state_ = false;
bool robot_up_triggered_ = false;

bool robot_up_condition_active_ = false;
rclcpp::Time robot_up_condition_start_time_;

  double present_angle_ = 0.0;
  cango_msgs::msg::RobotControl latest_cmd_;

  rclcpp::Subscription<cango_msgs::msg::RobotControl>::SharedPtr sub_cmd_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_angle_;

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_current_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_position_;
  rclcpp::Publisher<cango_msgs::msg::RobotControl>::SharedPtr pub_final_cmd_;

  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ControlLogicNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}