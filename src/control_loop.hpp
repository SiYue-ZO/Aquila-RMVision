#pragma once

#include <atomic>
#include <chrono>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <thread>

#include "tasks/auto_aim/planner/planner.hpp"

namespace vision
{
class ControlLoop
{
public:
  ControlLoop(const std::string & config_path, bool auto_fire, double ttl_ms, double bullet_speed);
  ~ControlLoop();
  void publish(const std::optional<auto_aim::Target> & target,
               std::chrono::steady_clock::time_point pose_time);
  void clear(const std::string & reason);
  nlohmann::json status() const;

private:
  void run();
  auto_aim::Planner planner_;
  bool auto_fire_;
  double ttl_ms_, bullet_speed_;
  std::atomic<bool> quit_{false};
  mutable std::mutex mutex_;
  std::optional<auto_aim::Target> target_;
  std::chrono::steady_clock::time_point pose_time_{};
  uint64_t generation_ = 0;
  nlohmann::json snapshot_;
  std::thread worker_;
};
}  // namespace vision
