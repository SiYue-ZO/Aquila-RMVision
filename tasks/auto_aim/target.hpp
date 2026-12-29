#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <array>
#include <Eigen/Dense>
#include <chrono>
#include <limits>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "armor.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{

// 前哨站是共同中心、共同半径、三层装甲板的刚体，而不是三个独立目标。
// dz[i] 是第 i 块装甲板相对于中心的高度，三个 index 在圆周上相差 120 度。
struct OutpostState
{
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  double vyaw = 0.0;
  double radius = 0.2765;
  std::array<double, 3> dz{0.0, 0.0, 0.0};

  OutpostState predict(double dt) const;
  Eigen::Vector4d armor_xyza(std::size_t index) const;
  std::array<Eigen::Vector4d, 3> armor_xyza_list() const;
  bool radius_valid(double radius_min, double radius_max) const;
};

struct ArmorMatch
{
  int id = -1;
  double cost = std::numeric_limits<double>::infinity();
};

class Target
{
public:
  ArmorName name = ArmorName::not_armor;
  ArmorType armor_type = ArmorType::small;
  ArmorPriority priority = ArmorPriority::fifth;
  bool jumped = false;
  int last_id = 0;  // debug only

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig, double radius_min = 0.05, double radius_max = 0.5);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  void update(const Armor & armor);
  void update(const Armor & armor, int id);

  ArmorMatch match(const Armor & armor) const;
  int armor_count() const;

  Eigen::VectorXd ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;
  std::optional<OutpostState> outpost_state() const;

  bool diverged() const;

  bool convergened();

  /// 状态锚点时间（最近一次 update/predict 的时刻）；生产路径上即该帧的取帧时间戳。
  /// ⚠ plan() 内部会把锚点推进到 now + delay_time，所以"帧时间戳"必须在调用 plan() 前读取。
  std::chrono::steady_clock::time_point timestamp() const { return t_; }

  bool isinit = false;

  bool checkinit();

private:
  int armor_num_ = 0;
  int switch_count_ = 0;
  int update_count_ = 0;

  bool is_switch_ = false, is_converged_ = false;
  double radius_min_ = 0.05;
  double radius_max_ = 0.5;

  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;

  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  bool is_outpost() const;
  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
