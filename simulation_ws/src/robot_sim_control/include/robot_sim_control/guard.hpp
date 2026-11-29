#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace robot_sim_control
{
using Steady = std::chrono::steady_clock;
using Millis = std::chrono::milliseconds;
// 底盘坐标系下的前向速度（m/s）和偏航角速度（rad/s）。
struct Velocity { double linear{}; double angular{}; };
// 枚举值同时索引回拨后需要重新收齐的三种测量。
enum class Sensor : std::size_t { camera_info, scan, imu };
enum class Decision { accepted, limited, invalid, clock_unavailable };

// 独立于 ROS 的速度保护逻辑。stamp 是 Gazebo 仿真纳秒，now 是本机单调时刻。
class Guard
{
public:
  Guard(double linear_limit, double angular_limit, Millis timeout, Millis stall,
        Millis sensor_age = Millis(500))
  : linear_limit_(linear_limit), angular_limit_(angular_limit), timeout_(timeout), stall_(stall),
    sensor_age_(sensor_age)
  {
    if (!std::isfinite(linear_limit) || !std::isfinite(angular_limit) ||
        linear_limit <= 0 || angular_limit <= 0 || timeout.count() <= 0 || stall.count() <= 0 ||
        sensor_age.count() <= 0) {
      throw std::invalid_argument("invalid guard limits or deadlines");
    }
  }

  // 首帧、回拨或停滞后的首帧只建立时间基准，下一次时间戳递增才确认时钟在走。
  // 返回 true 表示发生回拨，供发布端立即发送零速。
  bool clock(std::int64_t stamp, Steady::time_point now)
  {
    const bool rewound = sim_stamp_ && stamp < *sim_stamp_;
    if (rewound) {
      waiting_for_sensors_ = true;
      sensor_stamps_.fill(std::nullopt);
    }
    if (!sim_stamp_ || rewound || now - progress_ >= stall_) {
      reset();
      advancing_ = false;
      progress_ = now;
    } else if (stamp > *sim_stamp_) {
      advancing_ = true;
      progress_ = now;
    }
    sim_stamp_ = stamp;
    if (waiting_for_sensors_ && advancing_) {
      // 在时钟回调统一核验，允许同一物理步的测量先于 /clock 到达。
      // 每类样本都要落在当前仿真时间窗口内，而且在最近的墙钟窗口内收到。
      waiting_for_sensors_ = !std::all_of(sensor_stamps_.begin(), sensor_stamps_.end(),
        [this, stamp, now](const auto & sample) {
          return sample && sample->stamp <= stamp &&
            std::chrono::nanoseconds(stamp - sample->stamp) <= sensor_age_ &&
            now - sample->received <= sensor_age_;
        });
    }
    return rewound;
  }

  void measured(Sensor sensor, std::int64_t stamp, Steady::time_point now = Steady::now())
  {
    // 只在回拨后收集候选样本。允许测量稍早于对应的 /clock 抵达，过滤远超当前时刻的旧数据。
    if (waiting_for_sensors_ && stamp >= 0 && sim_stamp_ &&
        (stamp <= *sim_stamp_ || std::chrono::nanoseconds(stamp - *sim_stamp_) <= sensor_age_)) {
      sensor_stamps_[static_cast<std::size_t>(sensor)] = Sample{stamp, now};
    }
  }

  bool waiting_for_sensors() const { return waiting_for_sensors_; }

  Decision command(const std::array<double, 6> & twist, Steady::time_point now)
  {
    // 按 linear.xyz、angular.xyz 接收整条 Twist。任一分量非法就撤销上一条速度。
    for (const double value : twist) {
      if (!std::isfinite(value)) {
        reset();
        return Decision::invalid;
      }
    }
    if (!ready(now)) {
      // 等待期间收到的命令直接作废，恢复后必须重新发令。
      reset();
      return Decision::clock_unavailable;
    }
    // 差速底盘仅接受前向速度与偏航角速度，其余分量不送给执行器。
    velocity_ = {std::clamp(twist[0], -linear_limit_, linear_limit_),
                 std::clamp(twist[5], -angular_limit_, angular_limit_)};
    received_ = now;
    return velocity_.linear == twist[0] && velocity_.angular == twist[5] ?
      Decision::accepted : Decision::limited;
  }

  Velocity output(Steady::time_point now)
  {
    // 定时器每次发布前重算有效性。即使 /clock 或上游发布者静默，也能清掉过期速度。
    if (!received_ || now - *received_ >= timeout_ || !ready(now)) {
      reset();
    }
    return velocity_;
  }

  // 记录当前是否留有获准命令，零速命令也算在内。
  bool armed() const { return received_.has_value(); }

private:
  bool ready(Steady::time_point now) const { return advancing_ && !waiting_for_sensors_ && now - progress_ < stall_; }
  void reset() { received_.reset(); velocity_ = {}; }
  double linear_limit_, angular_limit_;
  Millis timeout_, stall_;
  struct Sample { std::int64_t stamp; Steady::time_point received; };
  Millis sensor_age_;
  std::array<std::optional<Sample>, 3> sensor_stamps_{};
  bool waiting_for_sensors_{false};
  std::optional<std::int64_t> sim_stamp_;
  // 建立时间基准或观察到 /clock 前进时更新，连续重复的时间戳不能延长放行期。
  Steady::time_point progress_{};
  bool advancing_{false};
  std::optional<Steady::time_point> received_;
  Velocity velocity_;
};
}  // namespace robot_sim_control
