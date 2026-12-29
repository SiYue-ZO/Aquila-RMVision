#include "io/gimbal/pose_provider.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>

void check(bool value) { if (!value) throw std::runtime_error("pose replay check failed"); }
int main() {
  using namespace std::chrono_literals;
  const auto path = std::filesystem::temp_directory_path()/ ("sp-pose-"+std::to_string(getpid())+".jsonl");
  const auto epoch=vision::Clock::now();
  {
    std::ofstream f(path);
    f << "{\"t_ms\":0,\"q_wxyz\":[1,0,0,0]}\n"
         "{\"t_ms\":100,\"q_wxyz\":[0,0,0,1]}\n";
  }
  vision::ReplayPoseProvider poses(path.string(),epoch);
  const auto middle=poses.at(epoch+50ms);
  check(middle && middle->simulated);
  check(std::abs(std::abs(middle->orientation.w())-std::sqrt(0.5))<1e-9);
  check(!poses.at(epoch-51ms));
  check(!poses.at(epoch+151ms));
  {
    std::ofstream f(path);
    f << "{\"t_ms\":0,\"q_wxyz\":[0,0,0,0]}\n";
  }
  bool rejected=false;
  try { vision::ReplayPoseProvider invalid(path.string(),epoch); } catch (...) { rejected=true; }
  check(rejected);
  {
    std::ofstream f(path);
    f << "{\"t_ms\":1,\"q_wxyz\":[1,0,0,0]}\n"
         "{\"t_ms\":1,\"q_wxyz\":[1,0,0,0]}\n";
  }
  rejected=false;
  try { vision::ReplayPoseProvider invalid(path.string(),epoch); } catch (...) { rejected=true; }
  check(rejected);
  std::filesystem::remove(path);
  std::cout << "PASS: replay interpolation, timestamp bounds and invalid samples\n";
}
