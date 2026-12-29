#include "src/calibration_state.hpp"
#include <iostream>
#include <stdexcept>

int main() {
  auto cfg=YAML::LoadFile("configs/auto_aim.yaml");
  if (vision::calibrationError(cfg,"test",640,480,"RGGB",false)!="not_calibrated")
    throw std::runtime_error("Uncalibrated placeholders accepted");
  auto c=cfg["calibration"];
  c["enabled"]=true; c["camera_sn"]="test"; c["width"]=640; c["height"]=480;
  c["intrinsics_validated"]=true;
  c["bayer"]="RGGB"; c["flip"]=false;
  c["offset_x"]=0; c["offset_y"]=0;
  cfg["camera_matrix"]=std::vector<double>{500,0,320,0,500,240,0,0,1};
  if (!vision::calibrationError(cfg,"test",640,480,"RGGB",false).empty())
    throw std::runtime_error("Valid fixture rejected");
  if (vision::calibrationError(cfg,"other",640,480,"RGGB",false).empty())
    throw std::runtime_error("Different camera accepted");
  if (vision::calibrationError(cfg,"test",640,480,"BGGR",false).empty())
    throw std::runtime_error("Different pixel geometry accepted");
  if (vision::calibrationError(cfg,"test",640,480,"RGGB",false,2,0).empty())
    throw std::runtime_error("Shifted crop accepted as the same calibration");
  cfg["R_camera2gimbal"]=std::vector<double>{1,0,0,0,1,0,0,0,-1};
  if (vision::calibrationError(cfg,"test",640,480,"RGGB",false).empty())
    throw std::runtime_error("Reflection accepted as a rotation");
  std::cout << "PASS: calibration identity, shape and physical rotation guards\n";
}
