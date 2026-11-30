// Lightweight replacement for the Python joint_state_publisher on the Pi.
// The TurtleBot 4 URDF has four non-fixed joints (wheels and wheel drops) that the
// stock publisher always reports at position 0. robot_state_publisher needs them
// to publish the wheel TFs. One preallocated message, no Python interpreter.
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

class WheelJointStates : public rclcpp::Node
{
public:
  WheelJointStates()
  : Node("joint_state_publisher")
  {
    const auto names = declare_parameter<std::vector<std::string>>("joint_names", {
        "wheel_drop_left_joint", "left_wheel_joint", "wheel_drop_right_joint", "right_wheel_joint"});
    const double rate = declare_parameter<double>("rate", 10.0);
    if (names.empty() || !std::isfinite(rate) || rate <= 0.0 || rate > 100.0) {
      throw std::invalid_argument("joint_names must be non-empty; rate must be in (0, 100] Hz");
    }
    msg_.name = names;
    msg_.position.assign(names.size(), 0.0);
    pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] {
        msg_.header.stamp = now();
        pub_->publish(msg_);
      });
  }

private:
  sensor_msgs::msg::JointState msg_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WheelJointStates>());
  rclcpp::shutdown();
  return 0;
}
