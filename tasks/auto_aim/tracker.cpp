#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now())
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;
  const auto camera = yaml["camera_matrix"].as<std::vector<double>>();
  if (camera.size() != 9) throw std::invalid_argument("Tracker: camera_matrix must have 9 entries");
  const int width = yaml["image_width"] ? yaml["image_width"].as<int>()
                    : yaml["roi_width"] ? yaml["roi_width"].as<int>()
                    : static_cast<int>(std::lround(2 * camera[2]));
  const int height = yaml["image_height"] ? yaml["image_height"].as<int>()
                     : yaml["roi_height"] ? yaml["roi_height"].as<int>()
                     : static_cast<int>(std::lround(2 * camera[5]));
  set_image_size({width, height});
  // 新字段均提供默认值，使已有配置文件仍可直接运行。
  outpost_radius_ = yaml["outpost_radius"] ? yaml["outpost_radius"].as<double>() : 0.2765;
  outpost_radius_min_ =
    yaml["outpost_radius_min"] ? yaml["outpost_radius_min"].as<double>() : 0.05;
  outpost_radius_max_ =
    yaml["outpost_radius_max"] ? yaml["outpost_radius_max"].as<double>() : 0.5;
  outpost_center_z_variance_ =
    yaml["outpost_center_z_variance"] ? yaml["outpost_center_z_variance"].as<double>() : 1e-4;
  outpost_dz_variance_ =
    yaml["outpost_dz_variance"] ? yaml["outpost_dz_variance"].as<double>() : 0.2;
}

std::string Tracker::state() const { return state_; }

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  const auto t_frame0 = std::chrono::steady_clock::now();
  ++stats_.frames;
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  // Keep only the configured enemy color when color filtering is requested.
  if (use_enemy_color)
    armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // 优先选择靠近图像中心的装甲板
  const auto t_sort0 = std::chrono::steady_clock::now();
  armors.sort([this](const Armor & a, const Armor & b) {
    const auto img_center = image_center_;
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });
  stats_.sort_ms += std::chrono::duration<double, std::milli>(
                      std::chrono::steady_clock::now() - t_sort0)
                      .count();

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  state_machine(found);

  // 发散检测
  const auto t_check0 = std::chrono::steady_clock::now();
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    stats_.check_ms += std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - t_check0)
                         .count();
    stats_.total_ms += std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - t_frame0)
                         .count();
    return {};
  }

  // 收敛效果检测：
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    tools::logger()->debug("[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  stats_.check_ms += std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t_check0)
                       .count();

  if (state_ == "lost") {
    stats_.total_ms += std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - t_frame0)
                         .count();
    return {};
  }

  const auto t_copy0 = std::chrono::steady_clock::now();
  std::list<Target> targets = {target_};
  stats_.copy_ms += std::chrono::duration<double, std::milli>(
                      std::chrono::steady_clock::now() - t_copy0)
                      .count();
  stats_.total_ms += std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t_frame0)
                       .count();
  return targets;
}

void Tracker::set_image_size(cv::Size size)
{
  if (size.width <= 0 || size.height <= 0)
    throw std::invalid_argument("Tracker: image dimensions must be positive");
  image_center_ = {size.width * 0.5F, size.height * 0.5F};
}

void Tracker::reset()
{
  state_ = "lost";
  detect_count_ = temp_lost_count_ = 0;
  target_ = Target{};
  last_timestamp_ = std::chrono::steady_clock::now();
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  const auto t_solve0 = std::chrono::steady_clock::now();
  solver_.solve(armor);
  stats_.solve_ms += std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t_solve0)
                       .count();

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 2, P0_dig);
  }

  else if (armor.name == ArmorName::outpost) {
    // [cx, vx, cy, vy, cz, vz, yaw, vyaw, r, dz0, dz1, dz2]
    Eigen::VectorXd P0_dig{{
      1, 64, 1, 64, outpost_center_z_variance_, outpost_center_z_variance_, 0.4, 100, 1e-4,
      outpost_dz_variance_, outpost_dz_variance_, outpost_dz_variance_}};
    target_ = Target(
      armor, t, outpost_radius_, 3, P0_dig, outpost_radius_min_, outpost_radius_max_);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig);
  }

  else {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 4, P0_dig);
  }

  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  const auto t_pred0 = std::chrono::steady_clock::now();
  target_.predict(t);
  stats_.predict_ms += std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - t_pred0)
                         .count();

  struct MatchedArmor
  {
    Armor * armor;
    ArmorMatch match;
  };
  std::vector<MatchedArmor> matches;

  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;

    const auto t_solve0 = std::chrono::steady_clock::now();
    solver_.solve(armor);
    stats_.solve_ms += std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t_solve0).count();
    const auto match = target_.match(armor);
    if (match.id >= 0) matches.push_back({&armor, match});
  }

  if (matches.empty()) return false;

  // 同一预测 index 在一帧内只接受代价最小的一条观测，避免重复校正同一装甲板。
  std::sort(matches.begin(), matches.end(), [](const MatchedArmor & a, const MatchedArmor & b) {
    return a.match.cost < b.match.cost;
  });
  std::vector<bool> updated(target_.armor_count(), false);
  for (const auto & candidate : matches) {
    if (updated[candidate.match.id]) continue;
    target_.update(*candidate.armor, candidate.match.id);
    updated[candidate.match.id] = true;
  }

  return true;
}

}  // namespace auto_aim
