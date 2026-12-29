#include "src/control_loop.hpp"
#include <iostream>
#include <stdexcept>

int main() {
  using namespace std::chrono_literals;
  auto_aim::Armor armor(0,1,0.9f,{0,0,80,30},{{0,0},{80,0},{80,30},{0,30}});
  armor.xyz_in_world={3,0,0.1}; armor.ypr_in_world={0,0,0};
  armor.ypd_in_world={0,0,3};
  Eigen::VectorXd p=Eigen::VectorXd::Ones(11);
  auto_aim::Target target(armor,std::chrono::steady_clock::now(),0.2,4,p);
  vision::ControlLoop loop("configs/auto_aim.yaml",true,60,22);
  loop.publish(target,std::chrono::steady_clock::now());
  std::this_thread::sleep_for(120ms);
  auto status=loop.status();
  if (status.at("control").get<bool>() || status.at("fire").get<bool>() ||
      status.at("reason")!="expired") throw std::runtime_error("Old target remained active");
  loop.clear("camera_timeout");
  status=loop.status();
  if (status.at("reason")!="camera_timeout" || status.at("planned_control").get<bool>())
    throw std::runtime_error("Clear retained a previous command");
  std::cout << "PASS: no-new-frame expiry and explicit target invalidation\n";
}
