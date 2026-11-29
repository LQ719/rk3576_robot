#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_sim_control/guard.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace rc = robot_sim_control;
using Twist = geometry_msgs::msg::Twist;
using ClockMsg = rosgraph_msgs::msg::Clock;

// /cmd_vel 在这里接受检查。桥只将 /sim/cmd_vel_safe 单向转发给 Gazebo 的 DiffDrive。
class ControlGuard : public rclcpp::Node
{
public:
  ControlGuard() : Node("control_guard"),
    guard_(declare_parameter<double>("max_linear", 0.3),
           declare_parameter<double>("max_angular", 1.0),
           rc::Millis(declare_parameter<int>("timeout_ms", 500)),
           rc::Millis(declare_parameter<int>("clock_stall_ms", 250)),
           rc::Millis(declare_parameter<int>("reset_sensor_max_age_ms", 500)))
  {
    const double hz = declare_parameter<double>("output_hz", 20.0);
    if (!std::isfinite(hz) || hz < 1.0 || hz > 1000.0) {
      throw std::invalid_argument("output_hz must be in [1, 1000]");
    }
    // 速度通道可靠、易失、深度 1，晚加入的订阅者不会收到历史指令。
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    safe_ = create_publisher<Twist>("/sim/cmd_vel_safe", qos);
    cmd_ = create_subscription<Twist>("/cmd_vel", qos, [this](Twist::ConstSharedPtr msg) {
      // 有效输入留给定时器按固定频率发布，非法数值则在当前回调内先发布一次零速。
      const auto result = guard_.command(
        {msg->linear.x, msg->linear.y, msg->linear.z, msg->angular.x, msg->angular.y, msg->angular.z},
        rc::Steady::now());
      if (result == rc::Decision::invalid) {
        RCLCPP_WARN_THROTTLE(get_logger(), wall_log_clock_, 1000, "Non-finite Twist rejected; stop");
        safe_->publish(Twist{});
      } else if (result == rc::Decision::limited) {
        RCLCPP_WARN_THROTTLE(get_logger(), wall_log_clock_, 2000, "Twist limited");
      } else if (result == rc::Decision::clock_unavailable) {
        RCLCPP_WARN_THROTTLE(get_logger(), wall_log_clock_, 2000, "Waiting for advancing /clock or fresh post-reset sensors");
      }
    });
    clock_ = create_subscription<ClockMsg>("/clock", rclcpp::ClockQoS(),
      [this](ClockMsg::ConstSharedPtr msg) {
        // 保存判定前的状态，用于仅在三类测量全部就绪的那一次时钟回调报告恢复。
        const bool waiting = guard_.waiting_for_sensors();
        if (guard_.clock(rclcpp::Time(msg->clock).nanoseconds(), rc::Steady::now())) {
          safe_->publish(Twist{});
          RCLCPP_WARN(get_logger(), "Clock rewound; stop until camera_info, scan and IMU enter new time");
        } else if (waiting && !guard_.waiting_for_sensors()) {
          RCLCPP_INFO(get_logger(), "Post-reset sensors ready; waiting for a new Twist");
        }
      });
    // 只订阅时标所需的小消息，相机使用 CameraInfo，与渲染帧共用采样时刻。
    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
    camera_ = create_subscription<sensor_msgs::msg::CameraInfo>("/camera/camera_info", sensor_qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
        guard_.measured(rc::Sensor::camera_info, rclcpp::Time(m->header.stamp).nanoseconds());
      });
    scan_ = create_subscription<sensor_msgs::msg::LaserScan>("/scan", sensor_qos,
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        guard_.measured(rc::Sensor::scan, rclcpp::Time(m->header.stamp).nanoseconds());
      });
    imu_ = create_subscription<sensor_msgs::msg::Imu>("/imu", sensor_qos,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        guard_.measured(rc::Sensor::imu, rclcpp::Time(m->header.stamp).nanoseconds());
      });
    // 墙钟定时器在仿真暂停时仍触发。先记下是否持有指令，过期转为停车时只记一次日志。
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz), [this]() {
      const bool active = guard_.armed();
      const auto cmd = guard_.output(rc::Steady::now());
      if (active && !guard_.armed()) {
        RCLCPP_WARN(get_logger(), "Command or simulation clock expired; stop");
      }
      Twist msg;
      msg.linear.x = cmd.linear;
      msg.angular.z = cmd.angular;
      safe_->publish(msg);
    });
  }

private:
  rc::Guard guard_;
  rclcpp::Clock wall_log_clock_{RCL_STEADY_TIME};
  rclcpp::Publisher<Twist>::SharedPtr safe_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_;
  rclcpp::Subscription<ClockMsg>::SharedPtr clock_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControlGuard>());
  rclcpp::shutdown();
  return 0;
}
