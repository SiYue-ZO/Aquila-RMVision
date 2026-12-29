#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

namespace {
void expect(bool ok, const char * message) {
  if (!ok) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
}
int main() {
  const auto path = std::filesystem::temp_directory_path() /
                    ("sp-core-test-" + std::to_string(getpid()) + ".yaml");
  struct Cleanup { std::filesystem::path p; ~Cleanup() { std::filesystem::remove(p); } } cleanup{path};
  std::ofstream(path) << R"(enemy_color: red
image_width: 640
image_height: 480
camera_matrix: [1000, 0, 320, 0, 1000, 240, 0, 0, 1]
distort_coeffs: [0, 0, 0, 0, 0]
R_camera2gimbal: [0, 0, 1, -1, 0, 0, 0, -1, 0]
t_camera2gimbal: [0, 0, 0]
R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]
min_detect_count: 2
max_temp_lost_count: 3
outpost_max_temp_lost_count: 5
yaw_offset: 0
pitch_offset: 0
fire_thresh: 0.0035
decision_speed: 7
high_speed_delay_time: 0.03
low_speed_delay_time: 0.015
max_yaw_acc: 50
Q_yaw: [9000000, 0]
R_yaw: [1]
max_pitch_acc: 100
Q_pitch: [9000000, 0]
R_pitch: [1]
)";
  auto_aim::Solver solver(path.string());
  auto_aim::Tracker tracker(path.string(), solver);
  expect(tracker.image_center() == cv::Point2f(320,240), "configured image center");
  tracker.set_image_size({1280,1024});
  expect(tracker.image_center() == cv::Point2f(640,512), "runtime ROI image center");
  tracker.set_image_size({640,480});
  const auto points = solver.reproject_armor({3,0,0},0,auto_aim::small,auto_aim::three);
  auto_aim::Armor a(1,3,0.9F,cv::boundingRect(points),points);
  auto far = a;
  far.center += cv::Point2f(300, 250);
  for (auto & point : far.points) point += cv::Point2f(300, 250);
  std::list<auto_aim::Armor> observations{far, a};
  const auto t = std::chrono::steady_clock::now();
  auto targets = tracker.track(observations,t);
  expect(targets.size()==1,"initial ordinary armor model");
  expect(observations.front().center == a.center,"center sorting uses actual image geometry");
  expect(targets.front().armor_count()==4,"ordinary model has four armor plates");
  expect((observations.front().xyz_in_world-Eigen::Vector3d(3,0,0)).norm()<0.01,"PnP coordinate round trip");
  tracker.reset();
  std::list<auto_aim::Armor> empty;
  expect(tracker.track(empty,t).empty(),"reset revokes target");
  auto_aim::Armor friendly(0,3,0.9F,cv::boundingRect(points),points);
  std::list<auto_aim::Armor> colors{friendly};
  expect(tracker.track(colors,t).empty(),"friendly filtered");
  colors={friendly};
  expect(!tracker.track(colors,t,false).empty(),"color filter flag honored");

  auto_aim::Planner planner(path.string());
  expect(!planner.plan(std::nullopt,22).control,"no target produces zero plan");
  expect(!planner.plan(auto_aim::Target{},22).control,"uninitialised target rejected");
  const auto plan = planner.plan(auto_aim::Target(3,0,0.2,0.1),22);
  expect(plan.control && std::isfinite(plan.yaw) && std::isfinite(plan.pitch),"finite plan for reachable target");
  expect(std::abs(plan.yaw_acc)<=50.1 && std::abs(plan.pitch_acc)<=100.1,"MPC acceleration bounds");
  expect(!planner.plan(auto_aim::Target(1000,0,0.2,0.1),22).control,"unreachable ballistic target rejected");
  expect(!planner.plan(auto_aim::Target(std::numeric_limits<double>::quiet_NaN(),0,0.2,0.1),22).control,
         "nonfinite target rejected");
  expect(!planner.plan(auto_aim::Target(3,1e300,0.2,0.1),22).control,
         "corrupt finite angular speed cannot enter angle wrapping loop");
  expect(planner.debug_xyza.isZero(), "invalid target clears aim diagnostics");

  const auto valid = YAML::LoadFile(path.string());
  const auto expect_bad_config = [&](const char * key, const char * value) {
    auto changed = YAML::Clone(valid);
    changed[key] = YAML::Load(value);
    { std::ofstream output(path); output << changed; }
    bool rejected = false;
    try { auto_aim::Planner invalid(path.string()); }
    catch (const std::exception &) { rejected = true; }
    if (!rejected) { std::cerr << "Accepted invalid planner key: " << key << " = " << value << '\n'; std::exit(1); }
  };
  for (const auto key : {"Q_yaw", "Q_pitch"}) {
    for (const auto value : {"[]", "[1]", "[1, 2, 3]", "3", "null", "[-1, 0]", "[.nan, 0]", "[.inf, 0]", "[1e20, 0]"})
      expect_bad_config(key, value);
  }
  for (const auto key : {"R_yaw", "R_pitch"}) {
    for (const auto value : {"[]", "[1, 2]", "0", "[0]", "[-1]", "[.nan]", "[.inf]", "[1e20]"})
      expect_bad_config(key, value);
  }
  for (const auto key : {"max_yaw_acc", "max_pitch_acc"})
    for (const auto value : {"0", "-1", ".nan", ".inf", "1e20"}) expect_bad_config(key, value);
  for (const auto key : {"high_speed_delay_time", "low_speed_delay_time"})
    for (const auto value : {"-0.1", "1.1", ".nan", ".inf"}) expect_bad_config(key, value);
  for (const auto key : {"yaw_offset", "pitch_offset", "fire_thresh", "decision_speed"})
    for (const auto value : {"null", ".nan", ".inf", "1e20"}) expect_bad_config(key, value);
  expect_bad_config("yaw_offset", "181");
  expect_bad_config("pitch_offset", "91");
  expect_bad_config("fire_thresh", "0");
  expect_bad_config("fire_thresh", "-0.1");
  expect_bad_config("decision_speed", "-1");
  // Zero state cost is legal; input cost must remain strictly positive.
  auto zero_state_cost = YAML::Clone(valid);
  zero_state_cost["Q_yaw"] = YAML::Load("[0, 0]");
  zero_state_cost["Q_pitch"] = YAML::Load("[0, 0]");
  { std::ofstream output(path); output << zero_state_cost; }
  { auto_aim::Planner zero(path.string()); }

  std::cout << "PASS: tracker/coordinates, finite planner outputs and malformed configuration rejection\n";
}
