#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

// Linux terminal raw input
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

using namespace std::chrono_literals;

class TerminalRawMode
{
public:
  TerminalRawMode()
  {
    if (tcgetattr(STDIN_FILENO, &orig_) == 0) {
      termios raw = orig_;
      cfmakeraw(&raw);
      tcsetattr(STDIN_FILENO, TCSANOW, &raw);
      ok_ = true;
    }
  }

  ~TerminalRawMode()
  {
    if (ok_) {
      tcsetattr(STDIN_FILENO, TCSANOW, &orig_);
    }
  }

  TerminalRawMode(const TerminalRawMode&) = delete;
  TerminalRawMode& operator=(const TerminalRawMode&) = delete;

private:
  termios orig_{};
  bool ok_{false};
};

static int read_key_nonblocking(int timeout_ms = 100)
{
  fd_set set;
  FD_ZERO(&set);
  FD_SET(STDIN_FILENO, &set);

  timeval tv;
  tv.tv_sec  = timeout_ms / 1000;
  tv.tv_usec = (timeout_ms % 1000) * 1000;

  int rv = select(STDIN_FILENO + 1, &set, nullptr, nullptr, &tv);
  if (rv > 0 && FD_ISSET(STDIN_FILENO, &set)) {
    unsigned char c;
    if (read(STDIN_FILENO, &c, 1) == 1) return static_cast<int>(c);
  }
  return -1;
}

static double clamp(double v, double lo, double hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

class TeleopTwistStamped : public rclcpp::Node
{
public:
  TeleopTwistStamped() : Node("teleop_twist_stamped")
  {
    topic_ = declare_parameter<std::string>("cmd_vel_topic", "/diff_drive_controller/cmd_vel");

    lin_step_ = declare_parameter<double>("lin_step", 0.01);   // m/s per key
    ang_step_ = declare_parameter<double>("ang_step", 0.05);   // rad/s per key
    lin_max_  = declare_parameter<double>("lin_max", 0.20);    // m/s
    ang_max_  = declare_parameter<double>("ang_max", 0.60);    // rad/s
    rate_hz_  = declare_parameter<double>("publish_rate_hz", 20.0);

    // Match your topic info: BEST_EFFORT is safe for this controller setup
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
    pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(topic_, qos);

    auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&TeleopTwistStamped::tick, this));

    print_keys();

    key_thread_ = std::thread([this]() { keyboard_loop(); });
  }

  ~TeleopTwistStamped() override
  {
    stop_once();
    quit_.store(true);
    if (key_thread_.joinable()) key_thread_.join();
  }

private:
  void print_keys()
  {
    std::cout <<
      "\nTeleop (TwistStamped) -> " << topic_ << "\n"
      "----------------------------------------\n"
      "w/s : linear + / -\n"
      "a/d : angular + / -\n"
      "space : stop\n"
      "q/e : lin step up/down\n"
      "r/f : ang step up/down\n"
      "x : stop+quit\n\n"
      "Current:\n"
      "  lin_step=" << lin_step_ << "  lin_max=" << lin_max_ << "\n"
      "  ang_step=" << ang_step_ << "  ang_max=" << ang_max_ << "\n"
      << std::endl;
  }

  void publish_now(double lin, double ang)
  {
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = ""; // not required for diff_drive_controller
    msg.twist.linear.x  = lin;
    msg.twist.angular.z = ang;
    pub_->publish(msg);
  }

  void tick()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    publish_now(lin_, ang_);
  }

  void stop_once()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    lin_ = 0.0;
    ang_ = 0.0;
    publish_now(lin_, ang_);
  }

  void keyboard_loop()
  {
    TerminalRawMode raw;
    while (rclcpp::ok() && !quit_.load()) {
      int k = read_key_nonblocking(100);
      if (k < 0) continue;

      char key = static_cast<char>(k);
      bool changed = false;

      {
        std::lock_guard<std::mutex> lk(mtx_);
        switch (key) {
          case 'w': lin_ = clamp(lin_ + lin_step_, -lin_max_, lin_max_); changed = true; break;
          case 's': lin_ = clamp(lin_ - lin_step_, -lin_max_, lin_max_); changed = true; break;
          case 'a': ang_ = clamp(ang_ + ang_step_, -ang_max_, ang_max_); changed = true; break;
          case 'd': ang_ = clamp(ang_ - ang_step_, -ang_max_, ang_max_); changed = true; break;
          case ' ': lin_ = 0.0; ang_ = 0.0; changed = true; break;

          case 'q': lin_step_ = clamp(lin_step_ * 1.2, 0.001, 1.0); std::cout << "lin_step=" << lin_step_ << "\n"; break;
          case 'e': lin_step_ = clamp(lin_step_ * 0.8, 0.001, 1.0); std::cout << "lin_step=" << lin_step_ << "\n"; break;
          case 'r': ang_step_ = clamp(ang_step_ * 1.2, 0.01, 5.0);  std::cout << "ang_step=" << ang_step_ << "\n"; break;
          case 'f': ang_step_ = clamp(ang_step_ * 0.8, 0.01, 5.0);  std::cout << "ang_step=" << ang_step_ << "\n"; break;

          case 'x': quit_.store(true); break;
          default: break;
        }
      }

      if (changed) {
        std::lock_guard<std::mutex> lk(mtx_);
        publish_now(lin_, ang_);
      }
    }

    stop_once();
  }

private:
  std::string topic_;

  double lin_{0.0};
  double ang_{0.0};

  double lin_step_{0.01}, ang_step_{0.05};
  double lin_max_{0.20},  ang_max_{0.60};
  double rate_hz_{20.0};

  std::mutex mtx_;
  std::atomic<bool> quit_{false};

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread key_thread_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TeleopTwistStamped>());
  rclcpp::shutdown();
  return 0;
}
