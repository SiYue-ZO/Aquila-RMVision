#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <list>
#include <optional>

#include "plan.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tinympc/tiny_api.hpp"

namespace YAML { class Node; }

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

class Planner
{
public:
  Eigen::Vector4d debug_xyza = Eigen::Vector4d::Zero();
  Planner(const std::string & config_path);
  ~Planner();
  Planner(const Planner &) = delete;
  Planner & operator=(const Planner &) = delete;

  Plan plan(Target target, double bullet_speed);
  Plan plan(std::optional<Target> target, double bullet_speed);

  /// 最近一次 plan() 的耗时分解（ms），供链路时延观测使用：
  ///   last_ms      = 整次求解（含弹道飞行时间外推 + 轨迹外推 + 两次 MPC）
  ///   last_traj_ms = 轨迹外推（aim + get_trajectory，100 步 EKF 预测）
  ///   last_mpc_ms  = yaw/pitch 两次 tiny_solve
  double last_ms() const { return last_ms_; }
  double last_traj_ms() const { return last_traj_ms_; }
  double last_mpc_ms() const { return last_mpc_ms_; }
  double ms_ema() const { return ms_ema_; }

  /// 最近一次 plan(optional) 采用的延迟补偿值（high/low_speed_delay_time，按目标角速度选取）
  double last_delay_time() const { return last_delay_time_; }

private:
  double yaw_offset_;
  double pitch_offset_;
  double fire_thresh_;
  double low_speed_delay_time_, high_speed_delay_time_, decision_speed_;

  double last_ms_ = 0, last_traj_ms_ = 0, last_mpc_ms_ = 0, ms_ema_ = 0;
  double last_delay_time_ = 0;

  TinySolver * yaw_solver_ = nullptr;
  TinySolver * pitch_solver_ = nullptr;

  void setup_yaw_solver(const YAML::Node & yaml);
  void setup_pitch_solver(const YAML::Node & yaml);

  Eigen::Matrix<double, 2, 1> aim(const Target & target, double bullet_speed);
  Trajectory get_trajectory(Target & target, double yaw0, double bullet_speed);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__PLANNER_HPP