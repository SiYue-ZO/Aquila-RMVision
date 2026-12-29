#ifndef AUTO_AIM_PLAN_HPP
#define AUTO_AIM_PLAN_HPP

namespace auto_aim
{
/// Algorithm output in world-frame radians. Wire encoding belongs to the device adapter.
struct Plan
{
  bool control = false;
  bool fire = false;
  float target_yaw = 0;
  float target_pitch = 0;
  float yaw = 0;
  float yaw_vel = 0;
  float yaw_acc = 0;
  float pitch = 0;
  float pitch_vel = 0;
  float pitch_acc = 0;
};
}  // namespace auto_aim
#endif
