#include "planner.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace
{
inline double ms_since(const std::chrono::steady_clock::time_point & t0)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
double scalar(const YAML::Node & yaml, const char * key, double minimum, double maximum,
              bool positive = false)
{
  if (!yaml[key] || !yaml[key].IsScalar())
    throw std::invalid_argument(std::string("Planner: missing scalar ") + key);
  const double value = yaml[key].as<double>();
  if (!std::isfinite(value) || value < minimum || value > maximum || (positive && value <= 0))
    throw std::invalid_argument(std::string("Planner: out-of-range ") + key);
  return value;
}

std::vector<double> weights(const YAML::Node & yaml, const char * key, std::size_t count,
                            bool positive)
{
  const auto node = yaml[key];
  if (!node || !node.IsSequence() || node.size() != count)
    throw std::invalid_argument(std::string("Planner: invalid weight dimensions for ") + key);
  const auto values = node.as<std::vector<double>>();
  for (double value : values)
    if (!std::isfinite(value) || value < 0 || value > 1e12 || (positive && value <= 0))
      throw std::invalid_argument(std::string("Planner: invalid weight value in ") + key);
  return values;
}

bool usableState(const auto_aim::Target & target)
{
  const auto state = target.ekf_x();
  // The shared angle normalizer uses repeated turns. Reject corrupt finite angular values
  // before a predict() can turn them into an unbounded wrapping loop.
  return target.armor_count() > 0 && state.size() >= 8 && state.allFinite() &&
    std::abs(state[6]) <= CV_PI + 1e-6 && std::abs(state[7]) <= 1000;
}

void releaseSolver(TinySolver *& solver)
{
  if (!solver) return;
  delete solver->work;
  delete solver->cache;
  delete solver->settings;
  delete solver->solution;
  delete solver;
  solver = nullptr;
}

bool finiteCache(const TinySolver * solver)
{
  return solver && solver->work && solver->cache &&
    solver->cache->Kinf.allFinite() && solver->cache->Pinf.allFinite() &&
    solver->cache->Quu_inv.allFinite() && solver->cache->AmBKt.allFinite();
}

bool finiteSolution(const TinySolver * solver)
{
  return finiteCache(solver) && solver->work->x.allFinite() && solver->work->u.allFinite();
}

}  // namespace

namespace auto_aim
{
Planner::Planner(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  yaw_offset_ = scalar(yaml, "yaw_offset", -180, 180) / 57.3;
  pitch_offset_ = scalar(yaml, "pitch_offset", -90, 90) / 57.3;
  fire_thresh_ = scalar(yaml, "fire_thresh", 0, CV_PI, true);
  decision_speed_ = scalar(yaml, "decision_speed", 0, 1000);
  high_speed_delay_time_ = scalar(yaml, "high_speed_delay_time", 0, 1);
  low_speed_delay_time_ = scalar(yaml, "low_speed_delay_time", 0, 1);

  try {
    setup_yaw_solver(yaml);
    setup_pitch_solver(yaml);
  } catch (...) {
    releaseSolver(yaw_solver_);
    releaseSolver(pitch_solver_);
    throw;
  }
}

Planner::~Planner()
{
  releaseSolver(yaw_solver_);
  releaseSolver(pitch_solver_);
}

Plan Planner::plan(Target target, double bullet_speed)
{
  const auto t_plan0 = std::chrono::steady_clock::now();
  debug_xyza.setZero();
  last_ms_ = last_traj_ms_ = last_mpc_ms_ = 0;
  const auto state = target.ekf_x();
  if (!usableState(target)) return {};

  // 0. Check bullet speed
  if (!std::isfinite(bullet_speed) || bullet_speed < 10 || bullet_speed > 25) {
    bullet_speed = 22;
  }

  // 1. Predict fly_time
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  auto min_dist = 1e10;
  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
    }
  }
  if (!xyz.allFinite() || !std::isfinite(min_dist) || min_dist < 1e-6 || min_dist >= 1e10)
    return {};
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable || !std::isfinite(bullet_traj.fly_time)) return {};
  target.predict(bullet_traj.fly_time);

  // 2. Get trajectory
  double yaw0;
  Trajectory traj;
  const auto t_traj0 = std::chrono::steady_clock::now();
  try {
    yaw0 = aim(target, bullet_speed)(0);
    traj = get_trajectory(target, yaw0, bullet_speed);
    if (!std::isfinite(yaw0) || !traj.allFinite() || !debug_xyza.allFinite())
      throw std::runtime_error("Nonfinite aim trajectory");
  } catch (const std::exception & e) {
    last_traj_ms_ = ms_since(t_traj0);
    last_mpc_ms_ = 0;
    last_ms_ = ms_since(t_plan0);
    ms_ema_ = 0.9 * ms_ema_ + 0.1 * last_ms_;
    debug_xyza.setZero();
    tools::logger()->warn("Unsolvable target {:.2f}: {}", bullet_speed, e.what());
    return {false};
  }
  last_traj_ms_ = ms_since(t_traj0);

  // 3. Solve yaw
  const auto t_mpc0 = std::chrono::steady_clock::now();
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  if (tiny_set_x0(yaw_solver_, x0) != 0) { debug_xyza.setZero(); return {}; }

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  const int yaw_status = tiny_solve(yaw_solver_);
  // TinyMPC status 1 means the existing fixed iteration budget was exhausted. Keep
  // the established finite-iterate behavior; it is different from an invalid numerical result.
  if ((yaw_status != 0 && yaw_status != 1) || !finiteSolution(yaw_solver_)) {
    debug_xyza.setZero();
    return {};
  }

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  if (tiny_set_x0(pitch_solver_, x0) != 0) { debug_xyza.setZero(); return {}; }

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  const int pitch_status = tiny_solve(pitch_solver_);
  if ((pitch_status != 0 && pitch_status != 1) || !finiteSolution(pitch_solver_)) {
    debug_xyza.setZero();
    return {};
  }
  last_mpc_ms_ = ms_since(t_mpc0);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  auto shoot_offset_ = 2;
  plan.fire =
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;

  // Double-precision iterates can still overflow the public float command fields.
  for (float value : {plan.target_yaw, plan.target_pitch, plan.yaw, plan.yaw_vel, plan.yaw_acc,
                      plan.pitch, plan.pitch_vel, plan.pitch_acc}) {
    if (!std::isfinite(value)) { debug_xyza.setZero(); return {}; }
  }
  last_ms_ = ms_since(t_plan0);
  ms_ema_ = 0.9 * ms_ema_ + 0.1 * last_ms_;
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  debug_xyza.setZero();
  last_ms_ = last_traj_ms_ = last_mpc_ms_ = 0;
  last_delay_time_ = 0;
  if (!target.has_value()) return {};

  const auto state = target->ekf_x();
  if (!usableState(*target)) return {};
  last_delay_time_ =
    std::abs(state[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future =
    std::chrono::steady_clock::now() + std::chrono::microseconds(int(last_delay_time_ * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);
}

void Planner::setup_yaw_solver(const YAML::Node & yaml)
{
  const auto max_yaw_acc = scalar(yaml, "max_yaw_acc", 0, 1e6, true);
  const auto Q_yaw = weights(yaml, "Q_yaw", 2, false);
  const auto R_yaw = weights(yaml, "R_yaw", 1, true);

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  if (tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0) != 0 ||
      !finiteCache(yaw_solver_)) throw std::runtime_error("Planner: yaw TinyMPC setup failed");

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  if (tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max) != 0)
    throw std::runtime_error("Planner: yaw TinyMPC bounds rejected");

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const YAML::Node & yaml)
{
  const auto max_pitch_acc = scalar(yaml, "max_pitch_acc", 0, 1e6, true);
  const auto Q_pitch = weights(yaml, "Q_pitch", 2, false);
  const auto R_pitch = weights(yaml, "R_pitch", 1, true);

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  if (tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0) != 0 ||
      !finiteCache(pitch_solver_)) throw std::runtime_error("Planner: pitch TinyMPC setup failed");

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  if (tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max) != 0)
    throw std::runtime_error("Planner: pitch TinyMPC bounds rejected");

  pitch_solver_->settings->max_iter = 10;
}

Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  double yaw = 0;
  auto min_dist = 1e10;

  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
      yaw = xyza[3];
    }
  }
  if (!xyz.allFinite() || !std::isfinite(yaw) || min_dist < 1e-6 || min_dist >= 1e10)
    throw std::runtime_error("Invalid predicted armor geometry");
  debug_xyza = Eigen::Vector4d(xyz.x(), xyz.y(), xyz.z(), yaw);

  auto azim = std::atan2(xyz.y(), xyz.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable || !std::isfinite(bullet_traj.pitch) || !std::isfinite(bullet_traj.fly_time))
    throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}

Trajectory Planner::get_trajectory(Target & target, double yaw0, double bullet_speed)
{
  Trajectory traj;
  Eigen::Vector4d center_aim = Eigen::Vector4d::Zero();

  target.predict(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = aim(target, bullet_speed);

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto yaw_pitch = aim(target, bullet_speed);

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto yaw_pitch_next = aim(target, bullet_speed);
    if (i == HALF_HORIZON - 1) center_aim = debug_xyza;

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  debug_xyza = center_aim;
  return traj;
}

}  // namespace auto_aim