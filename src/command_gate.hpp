#pragma once

#include <chrono>

namespace vision
{
struct GateInput
{
  bool has_target = false;
  bool pose_valid = false;
  bool authorized = false;
  bool planning_only = true;
  bool auto_fire = false;
  bool planned_control = false;
  bool planned_fire = false;
  double target_age_ms = 0;
  double pose_age_ms = 0;
  double ttl_ms = 100;
};

struct GateOutput { bool control = false; bool fire = false; };

inline GateOutput gateCommand(const GateInput & input)
{
  const auto fresh = [&](double age) { return age >= 0 && age <= input.ttl_ms; };
  const bool control = input.has_target && input.pose_valid && input.authorized &&
    !input.planning_only && input.planned_control && fresh(input.target_age_ms) &&
    fresh(input.pose_age_ms);
  return {control, control && input.auto_fire && input.planned_fire};
}
}  // namespace vision
