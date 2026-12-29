#include "src/command_gate.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>

void check(bool value) { if (!value) std::exit(1); }
int main() {
  vision::GateInput input{true,true,true,false,true,true,true,10,10,100};
  check(vision::gateCommand(input).fire);
  input.auto_fire = false;
  check(vision::gateCommand(input).control && !vision::gateCommand(input).fire);
  input.planning_only = true;
  check(!vision::gateCommand(input).control);
  input.planning_only = false;
  input.authorized = false;
  check(!vision::gateCommand(input).control);
  input.authorized = true;
  for (double age : {-1.0, 100.01, std::numeric_limits<double>::quiet_NaN()}) {
    input.target_age_ms = age;
    check(!vision::gateCommand(input).control);
    input.target_age_ms = 10;
    input.pose_age_ms = age;
    check(!vision::gateCommand(input).control);
    input.pose_age_ms = 10;
  }
  input.has_target = false;
  check(!vision::gateCommand(input).control);
  std::cout << "PASS: command authorization and freshness\n";
}
