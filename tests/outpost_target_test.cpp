#include <cassert>
#include <cmath>
#include <numbers>

#include "tasks/auto_aim/target.hpp"

namespace
{
bool near(double actual, double expected, double epsilon = 1e-9)
{
  return std::abs(actual - expected) < epsilon;
}
}  // namespace

int main()
{
  auto_aim::OutpostState state;
  state.center = {1.0, 2.0, 0.0};
  state.velocity = {0.5, -0.25, 0.0};
  state.yaw = 0.0;
  state.vyaw = 2.0;
  state.radius = 0.3;
  state.dz = {0.1, 0.2, 0.3};

  const auto armors = state.armor_xyza_list();
  const auto two_pi_over_three = 2.0 * std::numbers::pi / 3.0;
  assert(near(armors[0][0], 0.7));
  assert(near(armors[0][1], 2.0));
  assert(near(armors[0][2], 0.1));
  assert(near(armors[1][0], 1.15));
  assert(near(armors[1][1], 2.0 - 0.3 * std::sin(two_pi_over_three)));
  assert(near(armors[1][2], 0.2));
  assert(near(armors[1][3], two_pi_over_three));
  assert(near(armors[2][0], 1.15));
  assert(near(armors[2][1], 2.0 + 0.3 * std::sin(two_pi_over_three)));
  assert(near(armors[2][2], 0.3));
  assert(near(armors[2][3], -two_pi_over_three));

  const auto predicted = state.predict(0.2);
  assert(near(predicted.center[0], 1.1));
  assert(near(predicted.center[1], 1.95));
  assert(near(predicted.yaw, 0.4));
  assert(predicted.radius_valid(0.05, 0.5));
  assert(!predicted.radius_valid(0.31, 0.5));
}
