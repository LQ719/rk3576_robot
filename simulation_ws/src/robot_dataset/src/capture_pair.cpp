// 仅接入采集进程自己的 Gazebo 分区。标准输入每行是一组底盘位姿，输出是同帧采样证明。
#include <ignition/transport/Node.hh>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/camera_info.pb.h>
#include <ignition/msgs/image.pb.h>
#include <ignition/msgs/pose_v.pb.h>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

namespace msgs = ignition::msgs;
using namespace std::chrono_literals;
using Stamp = int64_t;

Stamp stamp(const msgs::Header &h) {
  return h.stamp().sec() * 1000000000LL + h.stamp().nsec();
}

struct Pair {
  msgs::Image rgb, mask;
  msgs::CameraInfo info;
};

class Capture {
 public:
  Capture(std::string world, std::filesystem::path dir, double hz)
      : prefix_("/world/" + world), dir_(std::move(dir)), settle_(std::llround(2.e9 / hz)) {
    node_.Subscribe("/camera/image_raw", &Capture::rgb, this);
    node_.Subscribe("/dataset/instances/labels_map", &Capture::mask, this);
    node_.Subscribe("/camera/camera_info", &Capture::info, this);
    node_.Subscribe(prefix_ + "/pose/info", &Capture::pose, this);
  }

  void take(double x, double y, double z, double yaw) {
    msgs::Pose req;
    req.set_name("dataset_rig");
    req.mutable_position()->set_x(x);
    req.mutable_position()->set_y(y);
    req.mutable_position()->set_z(z);
    req.mutable_orientation()->set_w(std::cos(yaw / 2));
    req.mutable_orientation()->set_z(std::sin(yaw / 2));
    {
      std::lock_guard<std::mutex> lock(mu_);
      requested_ = req;
      applied_ = -1;
      frames_.clear();
    }
    msgs::Boolean reply;
    bool ok = false;
    if (!node_.Request(prefix_ + "/set_pose", req, 10000, reply, ok) || !ok || !reply.data())
      throw std::runtime_error("set_pose 服务未确认");
    std::unique_lock<std::mutex> lock(mu_);
    // 服务应答只代表入队。等待场景回读同一位姿，再等两个传感器周期。
    if (!cv_.wait_for(lock, 18s, [&] { return ready() != frames_.end(); }))
      throw std::runtime_error("位姿或双相机同步超时 applied=" + std::to_string(applied_) +
                               " rgb=" + std::to_string(lastRgb_) + " mask=" + std::to_string(lastMask_) +
                               " info=" + std::to_string(lastInfo_));
    auto it = ready();
    const auto &p = it->second;
    if (p.rgb.width() != p.mask.width() || p.rgb.height() != p.mask.height() ||
        p.rgb.width() != p.info.width() || p.rgb.height() != p.info.height() ||
        p.info.intrinsics().k_size() != 9 || p.info.projection().p_size() != 12)
      throw std::runtime_error("图像或内参尺寸不一致");
    write("rgb.bin", p.rgb);
    write("mask.bin", p.mask);
    std::cout << it->first << ' ' << applied_ << ' ' << p.rgb.width() << ' ' << p.rgb.height();
    for (double k : p.info.intrinsics().k()) std::cout << ' ' << k;
    for (double v : p.info.projection().p()) std::cout << ' ' << v;
    std::cout << std::endl;
  }

 private:
  std::map<Stamp, Pair>::iterator ready() {
    if (applied_ < 0) return frames_.end();
    for (auto it = frames_.lower_bound(applied_ + settle_); it != frames_.end(); ++it) {
      if (it->second.rgb.width() && it->second.mask.width() && it->second.info.width()) return it;
    }
    return frames_.end();
  }

  template<class M>
  void store(const M &msg, M Pair::*field, Stamp &latest) {
    std::lock_guard<std::mutex> lock(mu_);
    latest = stamp(msg.header());
    if (applied_ < 0 || latest < applied_ + settle_) return;
    frames_[latest].*field = msg;
    while (frames_.size() > 12) frames_.erase(frames_.begin());
    cv_.notify_one();
  }
  void rgb(const msgs::Image &msg) { store(msg, &Pair::rgb, lastRgb_); }
  void mask(const msgs::Image &msg) { store(msg, &Pair::mask, lastMask_); }
  void info(const msgs::CameraInfo &msg) { store(msg, &Pair::info, lastInfo_); }
  void pose(const msgs::Pose_V &msg) {
    std::lock_guard<std::mutex> lock(mu_);
    if (applied_ >= 0 || requested_.name().empty()) return;
    for (const auto &p : msg.pose()) {
      if (p.name() != requested_.name()) continue;
      const auto &a = p.position(), &b = requested_.position();
      const auto &q = p.orientation(), &r = requested_.orientation();
      if (std::abs(a.x()-b.x()) + std::abs(a.y()-b.y()) + std::abs(a.z()-b.z()) < 1e-5 &&
          std::abs(std::abs(q.w()*r.w() + q.z()*r.z()) - 1) < 1e-8)
        applied_ = stamp(msg.header());
    }
  }
  void write(const char *name, const msgs::Image &m) {
    if (m.pixel_format_type() != msgs::RGB_INT8 || m.step() != m.width()*3 ||
        m.data().size() != size_t(m.step())*m.height()) throw std::runtime_error("需要紧密排列的 RGB8 数据");
    std::ofstream file(dir_ / name, std::ios::binary);
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.write(m.data().data(), m.data().size());
  }
  std::string prefix_;
  std::filesystem::path dir_;
  Stamp settle_, applied_ = -1, lastRgb_ = -1, lastMask_ = -1, lastInfo_ = -1;
  msgs::Pose requested_;
  std::map<Stamp, Pair> frames_;
  std::mutex mu_;
  std::condition_variable cv_;
  ignition::transport::Node node_;
};

int main(int argc, char **argv) {
  try {
    if (argc != 4) throw std::runtime_error("用法: capture_pair 世界 临时目录 帧率");
    Capture capture(argv[1], argv[2], std::stod(argv[3]));
    std::cout << std::setprecision(17);
    double x, y, z, yaw;
    while (std::cin >> x >> y >> z >> yaw) capture.take(x, y, z, yaw);
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
