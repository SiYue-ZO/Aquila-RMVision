#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace vision
{
using Clock = std::chrono::steady_clock;

struct PoseSample
{
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  Clock::time_point timestamp{};
  bool simulated = false;
};

// The new MCU has no agreed wire protocol yet. No serial port is opened here.
// Replay times are relative milliseconds; quaternion order is w,x,y,z.
class ReplayPoseProvider
{
public:
  explicit ReplayPoseProvider(const std::string & path, Clock::time_point epoch = Clock::now())
  : epoch_(epoch)
  {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open pose replay: " + path);
    std::string line;
    double previous = -1;
    while (std::getline(input, line)) {
      if (line.empty()) continue;
      const auto row = nlohmann::json::parse(line);
      const double ms = row.at("t_ms").get<double>();
      const auto q = row.at("q_wxyz").get<std::vector<double>>();
      if (!std::isfinite(ms) || ms < 0 || ms > 86400000 || ms <= previous || q.size() != 4)
        throw std::runtime_error("Invalid pose replay time or quaternion shape");
      Eigen::Quaterniond rotation(q[0], q[1], q[2], q[3]);
      if (!rotation.coeffs().allFinite() || !std::isfinite(rotation.norm()) || rotation.norm() < 1e-6)
        throw std::runtime_error("Invalid replay quaternion");
      samples_.push_back({ms, rotation.normalized()});
      previous = ms;
    }
    if (samples_.empty()) throw std::runtime_error("Pose replay is empty");
  }

  std::optional<PoseSample> at(Clock::time_point timestamp) const
  {
    const double ms = std::chrono::duration<double, std::milli>(timestamp - epoch_).count();
    const auto it = std::lower_bound(samples_.begin(), samples_.end(), ms,
      [](const Entry & entry, double value) { return entry.ms < value; });
    if (it == samples_.begin() || it == samples_.end()) {
      const auto & nearest = it == samples_.end() ? samples_.back() : *it;
      if (std::abs(nearest.ms - ms) > 50) return std::nullopt;
      return PoseSample{nearest.q, epoch_ + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double, std::milli>(nearest.ms)), true};
    }
    const auto & before = *(it - 1);
    if (it->ms - before.ms > 100) return std::nullopt;
    const double ratio = (ms - before.ms) / (it->ms - before.ms);
    return PoseSample{before.q.slerp(ratio, it->q).normalized(), timestamp, true};
  }

private:
  struct Entry { double ms; Eigen::Quaterniond q; };
  Clock::time_point epoch_;
  std::vector<Entry> samples_;
};
}  // namespace vision
