#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>

#include <string>

class WheelSpeedMps : public rclcpp::Node
{
public:
  WheelSpeedMps() : Node("wheel_speed_mps")
  {
    left_joint_  = declare_parameter<std::string>("left_joint",  "base_left_wheel_joint");
    right_joint_ = declare_parameter<std::string>("right_joint", "base_right_wheel_joint");
    wheel_radius_ = declare_parameter<double>("wheel_radius", 0.07490);

    sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states",
      rclcpp::SensorDataQoS(),
      std::bind(&WheelSpeedMps::cb, this, std::placeholders::_1));

    pub_left_  = create_publisher<std_msgs::msg::Float64>("/left_wheel_speed_mps", 10);
    pub_right_ = create_publisher<std_msgs::msg::Float64>("/right_wheel_speed_mps", 10);

    RCLCPP_INFO(get_logger(), "wheel_radius=%.5f m", wheel_radius_);
  }

private:
  void cb(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    int li = -1, ri = -1;
    for (size_t i = 0; i < msg->name.size(); ++i) {
      if (msg->name[i] == left_joint_)  li = (int)i;
      if (msg->name[i] == right_joint_) ri = (int)i;
    }
    if (li < 0 || ri < 0) return;
    if (li >= (int)msg->velocity.size() || ri >= (int)msg->velocity.size()) return;

    const double left_rad_s  = msg->velocity[li];
    const double right_rad_s = msg->velocity[ri];

    const double left_mps  = left_rad_s  * wheel_radius_;
    const double right_mps = right_rad_s * wheel_radius_;

    std_msgs::msg::Float64 l; l.data = left_mps;
    std_msgs::msg::Float64 r; r.data = right_mps;

    pub_left_->publish(l);
    pub_right_->publish(r);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "L=%.6f m/s  R=%.6f m/s  (rad/s L=%.6f R=%.6f)",
      left_mps, right_mps, left_rad_s, right_rad_s);
  }

  std::string left_joint_;
  std::string right_joint_;
  double wheel_radius_{0.07490};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_left_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_right_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WheelSpeedMps>());
  rclcpp::shutdown();
  return 0;
}
