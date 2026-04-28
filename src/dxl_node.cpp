#include "rclcpp/rclcpp.hpp"
#include "dynamixel_sdk/dynamixel_sdk.h"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"

#include <cmath>
#include <chrono>
#include <string>

using namespace dynamixel;

#define PROTOCOL_VERSION 2.0

#define ADDR_OPERATING_MODE 11
#define ADDR_TORQUE_ENABLE 64
#define ADDR_GOAL_CURRENT 102
#define ADDR_GOAL_POSITION 116
#define ADDR_PRESENT_POSITION 132

#define TORQUE_DISABLE 0
#define TORQUE_ENABLE 1
#define CURRENT_BASED_POSITION_MODE 5

int angleToPosition(double angle_deg)
{
  return static_cast<int>(std::round(angle_deg / 360.0 * 4096.0));
}

double positionToAngle(int32_t position)
{
  return static_cast<double>(position) * 360.0 / 4096.0;
}

class DxlNode : public rclcpp::Node
{
public:
  DxlNode() : Node("dxl_node")
  {
    declare_parameter<std::string>("device_name", "/dev/ttyUSB0");
    declare_parameter<int>("dxl_id", 11);
    declare_parameter<int>("baudrate", 1000000);
    declare_parameter<int>("control_period_ms", 50);

    device_name_ = get_parameter("device_name").as_string();
    dxl_id_ = get_parameter("dxl_id").as_int();
    baudrate_ = get_parameter("baudrate").as_int();

    // 🔥 subscriber
    sub_current_ = create_subscription<std_msgs::msg::Int32>(
      "/dxl/goal_current",
      10,
      std::bind(&DxlNode::currentCallback, this, std::placeholders::_1)
    );

    sub_position_ = create_subscription<std_msgs::msg::Float64>(
      "/dxl/goal_position",
      10,
      std::bind(&DxlNode::positionCallback, this, std::placeholders::_1)
    );

    // 🔥 publisher
    pub_angle_ = create_publisher<std_msgs::msg::Float64>(
      "/dxl/present_angle",
      10
    );

    portHandler_ = PortHandler::getPortHandler(device_name_.c_str());
    packetHandler_ = PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    if (!portHandler_->openPort()) {
      RCLCPP_ERROR(get_logger(), "Failed to open port");
      rclcpp::shutdown();
      return;
    }

    if (!portHandler_->setBaudRate(baudrate_)) {
      RCLCPP_ERROR(get_logger(), "Failed to set baudrate");
      rclcpp::shutdown();
      return;
    }

    setupMotor();

    int period_ms = get_parameter("control_period_ms").as_int();

    timer_ = create_wall_timer(
      std::chrono::milliseconds(period_ms),
      std::bind(&DxlNode::controlLoop, this)
    );

    RCLCPP_INFO(get_logger(), "DXL Node (hardware only) started");
  }

  ~DxlNode()
  {
    if (portHandler_) {
      uint8_t dxl_error = 0;
      packetHandler_->write1ByteTxRx(
        portHandler_, dxl_id_, ADDR_TORQUE_ENABLE, TORQUE_DISABLE, &dxl_error);
      portHandler_->closePort();
    }
  }

private:

  void currentCallback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    goal_current_ = msg->data;
  }

  void positionCallback(const std_msgs::msg::Float64::SharedPtr msg)
  {
    goal_position_deg_ = msg->data;
  }

  void setupMotor()
  {
    uint8_t dxl_error = 0;

    packetHandler_->write1ByteTxRx(
      portHandler_, dxl_id_, ADDR_TORQUE_ENABLE, TORQUE_DISABLE, &dxl_error);

    packetHandler_->write1ByteTxRx(
      portHandler_, dxl_id_, ADDR_OPERATING_MODE,
      CURRENT_BASED_POSITION_MODE, &dxl_error);

    packetHandler_->write1ByteTxRx(
      portHandler_, dxl_id_, ADDR_TORQUE_ENABLE, TORQUE_ENABLE, &dxl_error);

    RCLCPP_INFO(get_logger(), "Motor setup complete");
  }

  void controlLoop()
  {
    uint8_t dxl_error = 0;
    int dxl_comm_result;

    // 🔥 write current
    dxl_comm_result = packetHandler_->write2ByteTxRx(
      portHandler_, dxl_id_, ADDR_GOAL_CURRENT, goal_current_, &dxl_error);

    if (dxl_comm_result != COMM_SUCCESS) {
      RCLCPP_WARN(get_logger(), "Write current failed");
    }

    // 🔥 write position
    int goal_pos = angleToPosition(goal_position_deg_);

    dxl_comm_result = packetHandler_->write4ByteTxRx(
      portHandler_, dxl_id_, ADDR_GOAL_POSITION, goal_pos, &dxl_error);

    if (dxl_comm_result != COMM_SUCCESS) {
      RCLCPP_WARN(get_logger(), "Write position failed");
    }

    // 🔥 read present angle
    int32_t present_position = 0;

    dxl_comm_result = packetHandler_->read4ByteTxRx(
      portHandler_, dxl_id_, ADDR_PRESENT_POSITION,
      reinterpret_cast<uint32_t *>(&present_position),
      &dxl_error);

    if (dxl_comm_result != COMM_SUCCESS) {
      RCLCPP_WARN(get_logger(), "Read position failed");
      return;
    }

    double angle = positionToAngle(present_position);

    std_msgs::msg::Float64 msg;
    msg.data = angle;

    pub_angle_->publish(msg);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "present_angle: %.2f deg | goal_current: %d",
      angle,
      goal_current_
    );
  }

  std::string device_name_;
  int dxl_id_;
  int baudrate_;

  int goal_current_ = 0;
  double goal_position_deg_ = 0.0;

  PortHandler *portHandler_;
  PacketHandler *packetHandler_;

  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_current_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_position_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_angle_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DxlNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}