#include "serial_link.hpp"

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace rp2350_steering
{
namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

constexpr std::string_view firmware_identity = "DAMVI_STEERING 1\n";
}  // namespace

class SteeringNode : public rclcpp::Node
{
public:
  SteeringNode()
  : Node("rp2350_steering")
  {
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;
    port_ = declare_parameter<std::string>("serial_port", "auto", read_only);
    servo_min_ = declare_parameter<double>("servo_min", 0.15, read_only);
    servo_max_ = declare_parameter<double>("servo_max", 0.85, read_only);
    pulse_min_ = declare_parameter<int64_t>("pulse_min_us", 750, read_only);
    pulse_max_ = declare_parameter<int64_t>("pulse_max_us", 2250, read_only);
    timeout_ = std::chrono::duration<double>(
      declare_parameter<double>("command_timeout_s", 0.25, read_only));

    if (port_.find_first_not_of(" \t\r\n\v\f") == std::string::npos) {
      throw std::invalid_argument("serial_port must identify the RP2350 USB CDC port");
    }
    if (!(0.0 <= servo_min_ && servo_min_ <= servo_max_ && servo_max_ <= 1.0)) {
      throw std::invalid_argument("servo limits must satisfy 0 <= servo_min <= servo_max <= 1");
    }
    if (!(500 <= pulse_min_ && pulse_min_ < pulse_max_ && pulse_max_ <= 2500)) {
      throw std::invalid_argument(
              "pulse limits must satisfy 500 <= pulse_min_us < pulse_max_us <= 2500");
    }
    if (!std::isfinite(timeout_.count()) || timeout_.count() <= 0.0) {
      throw std::invalid_argument("command_timeout_s must be finite and positive");
    }

    subscription_ = create_subscription<std_msgs::msg::Float64>(
      "commands/servo/position", rclcpp::QoS(1),
      [this](const std_msgs::msg::Float64 & message) {
        if (std::isfinite(message.data)) {
          command_ = Command{message.data, Clock::now()};
        } else {
          command_.reset();
          RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 2000, "Invalid servo position");
        }
      });
    timer_ = create_wall_timer(20ms, [this]() { update(); });
  }

  ~SteeringNode() override { close_link(); }

private:
  struct Command
  {
    double position;
    Clock::time_point received_at;
  };

  void update()
  {
    const auto now = Clock::now();
    try {
      if (!link_.is_open()) {
        if (now < retry_at_) {
          return;
        }
        device_ = port_ == "auto" ? find_steering_port() : port_;
        handshake_deadline_ = now + 1s;
        link_.open(device_);
        link_.write("HELLO\n");
        return;
      }

      if (handshake_deadline_) {
        reply_ += link_.read_available();
        if (reply_.compare(0, firmware_identity.size(), firmware_identity) == 0) {
          handshake_deadline_.reset();
          command_.reset();
          RCLCPP_INFO(get_logger(), "Steering firmware connected on %s", device_.c_str());
        } else if (now >= *handshake_deadline_ || reply_.size() >= 64) {
          throw std::runtime_error("RP2350 steering firmware did not identify itself");
        }
        return;
      }

      if (!command_ || now - command_->received_at > timeout_) {
        link_.write("OFF\n");
        return;
      }

      const double position = std::clamp(command_->position, servo_min_, servo_max_);
      const double width = pulse_min_ + position * (pulse_max_ - pulse_min_);
      const int pulse = static_cast<int>(std::nearbyint(width));
      char frame[7];
      std::snprintf(frame, sizeof(frame), "P%04d\n", pulse);
      link_.write(frame);
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), log_clock_, 5000, "Steering USB %s: %s", port_.c_str(), error.what());
      close_link();
      retry_at_ = Clock::now() + 1s;
    }
  }

  void close_link() noexcept
  {
    if (link_.is_open()) {
      if (!handshake_deadline_) {
        try {
          link_.write("OFF\n");
        } catch (const std::exception &) {
          // The firmware disables PWM if the USB link cannot deliver OFF.
        }
      }
      link_.close();
    }
    reply_.clear();
    handshake_deadline_.reset();
    command_.reset();
  }

  std::string port_;
  double servo_min_;
  double servo_max_;
  int64_t pulse_min_;
  int64_t pulse_max_;
  std::chrono::duration<double> timeout_;
  SerialLink link_;
  std::string device_;
  std::string reply_;
  std::optional<Clock::time_point> handshake_deadline_;
  Clock::time_point retry_at_{};
  std::optional<Command> command_;
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rp2350_steering

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<rp2350_steering::SteeringNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("rp2350_steering"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
