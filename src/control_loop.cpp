#include "control_loop.hpp"

#include <cmath>

#include "command_gate.hpp"

namespace vision
{
namespace
{
using Clock = std::chrono::steady_clock;
double age(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}
nlohmann::json disabled(const std::string & reason) {
  return {{"control", false}, {"fire", false}, {"planned_control", false},
          {"planned_fire", false}, {"reason", reason}, {"planning_only", true},
          {"hardware_tx", false}, {"simulated", true}};
}
}

ControlLoop::ControlLoop(const std::string & path, bool auto_fire, double ttl_ms, double speed)
: planner_(path), auto_fire_(auto_fire), ttl_ms_(ttl_ms), bullet_speed_(speed),
  snapshot_(disabled("no_target")), worker_(&ControlLoop::run, this) {}

ControlLoop::~ControlLoop() {
  quit_ = true;
  if (worker_.joinable()) worker_.join();
}

void ControlLoop::publish(const std::optional<auto_aim::Target> & target, Clock::time_point pose) {
  std::lock_guard<std::mutex> lock(mutex_);
  target_ = target;
  pose_time_ = pose;
  ++generation_;
  snapshot_ = disabled(target_ ? "awaiting_plan" : "no_target");
}

void ControlLoop::clear(const std::string & reason) {
  std::lock_guard<std::mutex> lock(mutex_);
  target_.reset();
  ++generation_;
  snapshot_ = disabled(reason);
}

nlohmann::json ControlLoop::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return snapshot_;
}

void ControlLoop::run() {
  while (!quit_) {
    std::optional<auto_aim::Target> target;
    Clock::time_point pose;
    uint64_t generation;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      target = target_;
      pose = pose_time_;
      generation = generation_;
    }
    if (target) {
      nlohmann::json result;
      try {
        const auto source = target->timestamp();
        if (age(source) > ttl_ms_ || age(pose) > ttl_ms_ || age(source) < 0 || age(pose) < 0) {
          result = disabled("expired");
        } else {
          const auto plan = planner_.plan(target, bullet_speed_);
          const double target_age = age(source), pose_age = age(pose);
          // Real MCU transport is intentionally unavailable in this release.
          const auto output = gateCommand({true, true, false, true, auto_fire_, plan.control,
            plan.fire, target_age, pose_age, ttl_ms_});
          result = disabled("planning_only");
          result.update({{"control", output.control}, {"fire", output.fire},
            {"planned_control", plan.control && target_age <= ttl_ms_ && pose_age <= ttl_ms_},
            {"planned_fire", plan.fire && auto_fire_ && target_age <= ttl_ms_ && pose_age <= ttl_ms_},
            {"target_age_ms", target_age}, {"pose_age_ms", pose_age},
            {"solve_ms", planner_.last_ms()}, {"yaw_rad", plan.yaw},
            {"pitch_rad", plan.pitch}, {"reference_yaw_rad", plan.target_yaw},
            {"reference_pitch_rad", plan.target_pitch}});
          const auto xyza = planner_.debug_xyza;
          if (plan.control && xyza.allFinite())
            result["aim_xyza"] = {xyza[0], xyza[1], xyza[2], xyza[3]};
        }
      } catch (const std::exception & e) {
        result = disabled(std::string("planner_error: ") + e.what());
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (generation == generation_) snapshot_ = std::move(result);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}
}  // namespace vision
