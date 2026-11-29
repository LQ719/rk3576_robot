#include <iostream>
#include <limits>
#include "robot_sim_control/guard.hpp"

using namespace robot_sim_control;
#define CHECK(test) do { if (!(test)) { std::cerr << "failed at " << __LINE__ << ": " #test << '\n'; return 1; } } while (false)

int main()
{
  // 手动推进单调时刻，精确检验边界。clock 的第一个参数另以仿真纳秒计。
  const Steady::time_point t{};
  Guard g(0.3, 1.0, Millis(500), Millis(250));
  std::array<double, 6> cmd{1., 0., 0., 0., 0., -2.};
  CHECK(g.output(t).linear == 0);
  CHECK(g.command(cmd, t) == Decision::clock_unavailable);
  g.clock(0, t);
  g.clock(1, t + Millis(1));
  CHECK(g.command(cmd, t + Millis(2)) == Decision::limited);
  CHECK(g.output(t + Millis(40)).angular == -1.);
  CHECK(g.output(t + Millis(40)).linear == 0.3);
  // 刷新时钟而不刷新指令，500 ms 边界必须停车。
  g.clock(2, t + Millis(200));
  g.clock(3, t + Millis(400));
  CHECK(g.output(t + Millis(501)).linear == 0.3);
  CHECK(g.output(t + Millis(502)).linear == 0.);
  cmd[0] = -0.12; cmd[5] = 0.4;
  CHECK(g.command(cmd, t + Millis(510)) == Decision::accepted);
  // 非有限值轮流放入六个分量，每轮先确认命令被撤销，再发有效命令恢复。
  for (std::size_t i = 0; i < cmd.size(); ++i) {
    for (double bad : {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
      auto invalid = cmd; invalid[i] = bad;
      CHECK(g.command(invalid, t + Millis(511)) == Decision::invalid);
      CHECK(!g.armed());
      CHECK(g.command(cmd, t + Millis(512)) == Decision::accepted);
    }
  }
  // 同一仿真时间戳重复到达，距上次推进恰好 250 ms 时应触发停滞保护。
  g.clock(3, t + Millis(640));
  CHECK(g.output(t + Millis(650)).linear == 0.);
  CHECK(g.command(cmd, t + Millis(651)) == Decision::clock_unavailable);
  g.clock(4, t + Millis(660));
  g.clock(5, t + Millis(665));
  CHECK(!g.armed());
  CHECK(g.command(cmd, t + Millis(666)) == Decision::accepted);
  // 回拨会清除已有指令。即使时钟重新前进，也要等三类测量属于新时间线。
  g.clock(0, t + Millis(670));
  CHECK(!g.armed());
  CHECK(g.command(cmd, t + Millis(671)) == Decision::clock_unavailable);
  g.clock(1, t + Millis(675));
  CHECK(g.output(t + Millis(680)).linear == 0.);
  CHECK(g.command(cmd, t + Millis(680)) == Decision::clock_unavailable);
  g.measured(Sensor::camera_info, 90, t + Millis(680));  // 上一时间线的残留样本
  g.measured(Sensor::imu, 1, t + Millis(680));
  g.measured(Sensor::scan, 1, t + Millis(680));
  g.clock(2, t + Millis(681));
  CHECK(g.waiting_for_sensors());
  g.measured(Sensor::camera_info, 2, t + Millis(680));
  g.clock(3, t + Millis(682));
  CHECK(!g.waiting_for_sensors() && !g.armed());
  CHECK(g.command(cmd, t + Millis(683)) == Decision::accepted);
  CHECK(g.output(t + Millis(684)).linear == -0.12);
  std::cout << "Guard unit checks passed\n";
  return 0;
}
