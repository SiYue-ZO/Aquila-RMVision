#include "target.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
OutpostState OutpostState::predict(double dt) const
{
  OutpostState state = *this;
  state.center += velocity * dt;
  state.yaw = tools::limit_rad(yaw + vyaw * dt);
  return state;
}

Eigen::Vector4d OutpostState::armor_xyza(std::size_t index) const
{
  if (index >= dz.size()) throw std::out_of_range("Outpost armor index out of range");

  const auto theta = tools::limit_rad(yaw + index * 2.0 * CV_PI / dz.size());
  return {
    center.x() - radius * std::cos(theta), center.y() - radius * std::sin(theta),
    center.z() + dz[index], theta};
}

std::array<Eigen::Vector4d, 3> OutpostState::armor_xyza_list() const
{
  return {armor_xyza(0), armor_xyza(1), armor_xyza(2)};
}

bool OutpostState::radius_valid(double radius_min, double radius_max) const
{
  return std::isfinite(radius) && radius >= radius_min && radius <= radius_max;
}

Target::Target(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig, double radius_min, double radius_max)
: name(armor.name),
  armor_type(armor.type),
  priority(armor.priority),
  jumped(false),
  last_id(0),
  armor_num_(armor_num),
  switch_count_(0),
  update_count_(0),
  is_switch_(false),
  is_converged_(false),
  radius_min_(radius_min),
  radius_max_(radius_max),
  t_(t)
{
  auto r = radius;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  // 旋转中心的坐标
  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];

  Eigen::VectorXd x0;
  if (is_outpost()) {
    // 前哨站中心高度强先验为 0，三个 dz 吸收三层装甲板各自的高度。
    x0 = Eigen::VectorXd{{
      center_x, 0, center_y, 0, 0, 0, ypr[0], 0, r, xyz[2], xyz[2], xyz[2]}};
  } else {
    // x vx y vy z vz a w r l h
    // a: angle
    // w: angular velocity
    // l: r2 - r1
    // h: z2 - z1
    x0 = Eigen::VectorXd{{center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, 0}};
  }
  if (P0_dig.size() != x0.size()) {
    throw std::invalid_argument("Target initial covariance has an invalid state dimension");
  }
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

Target::Target(double x, double vyaw, double radius, double h) : armor_num_(4)
{
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, vyaw, radius, 0, h}};
  Eigen::VectorXd P0_dig{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

void Target::predict(std::chrono::steady_clock::time_point t)
{
  auto dt = tools::delta_time(t, t_);
  predict(dt);
  t_ = t;
}

void Target::predict(double dt)
{
  const auto state_size = ekf_.x.size();
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(state_size, state_size);
  F(0, 1) = dt;
  F(2, 3) = dt;
  F(4, 5) = dt;
  F(6, 7) = dt;

  // Piecewise White Noise Model
  // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
  double v1, v2;
  if (name == ArmorName::outpost) {
    v1 = 10;   // 前哨站加速度方差
    v2 = 0.1;  // 前哨站角加速度方差
  } else {
    v1 = 100;  // 加速度方差
    v2 = 400;  // 角加速度方差
  }
  auto a = dt * dt * dt * dt / 4;
  auto b = dt * dt * dt / 2;
  auto c = dt * dt;
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(state_size, state_size);
  const auto set_cv_noise = [&](int position, int velocity, double variance) {
    Q(position, position) = a * variance;
    Q(position, velocity) = b * variance;
    Q(velocity, position) = b * variance;
    Q(velocity, velocity) = c * variance;
  };
  set_cv_noise(0, 1, v1);
  set_cv_noise(2, 3, v1);
  set_cv_noise(4, 5, v1);
  set_cv_noise(6, 7, v2);

  // 防止夹角求和出现异常值
  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    x_prior[6] = tools::limit_rad(x_prior[6]);
    return x_prior;
  };

  // 前哨站转速特判
  if (this->convergened() && this->name == ArmorName::outpost && std::abs(this->ekf_.x[7]) > 2)
    this->ekf_.x[7] = this->ekf_.x[7] > 0 ? 2.51 : -2.51;

  ekf_.predict(F, Q, f);
}

void Target::update(const Armor & armor)
{
  const auto matched = match(armor);
  if (matched.id >= 0) update(armor, matched.id);
}

ArmorMatch Target::match(const Armor & armor) const
{
  ArmorMatch matched;
  auto min_angle_error = 1e10;
  const std::vector<Eigen::Vector4d> & xyza_list = armor_xyza_list();

  std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
  for (int i = 0; i < armor_num_; i++) {
    xyza_i_list.push_back({xyza_list[i], i});
  }

  std::sort(
    xyza_i_list.begin(), xyza_i_list.end(),
    [](const std::pair<Eigen::Vector4d, int> & a, const std::pair<Eigen::Vector4d, int> & b) {
      Eigen::Vector3d ypd1 = tools::xyz2ypd(a.first.head(3));
      Eigen::Vector3d ypd2 = tools::xyz2ypd(b.first.head(3));
      return ypd1[2] < ypd2[2];
    });

  // 取距离最近的最多三个候选。双板平衡步兵只有两个候选，不能越界读取第三块。
  const auto candidate_count = std::min<std::size_t>(3, xyza_i_list.size());
  for (std::size_t i = 0; i < candidate_count; i++) {
    const auto & xyza = xyza_i_list[i].first;
    Eigen::Vector3d ypd = tools::xyz2ypd(xyza.head(3));
    auto angle_error = std::abs(tools::limit_rad(armor.ypr_in_world[0] - xyza[3])) +
                       std::abs(tools::limit_rad(armor.ypd_in_world[0] - ypd[0]));

    if (std::abs(angle_error) < std::abs(min_angle_error)) {
      matched.id = xyza_i_list[i].second;
      matched.cost = angle_error;
      min_angle_error = angle_error;
    }
  }

  return matched;
}

void Target::update(const Armor & armor, int id)
{
  if (id < 0 || id >= armor_num_) return;

  if (id != 0) jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_) switch_count_++;

  last_id = id;
  update_count_++;

  update_ypda(armor, id);
}

void Target::update_ypda(const Armor & armor, int id)
{
  //观测jacobi
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  // Eigen::VectorXd R_dig{{4e-3, 4e-3, 1, 9e-2}};
  auto center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
  auto delta_angle = tools::limit_rad(armor.ypr_in_world[0] - center_yaw);
  Eigen::VectorXd R_dig{
    {4e-3, 4e-3, log(std::abs(delta_angle) + 1) + 1,
     log(std::abs(armor.ypd_in_world[2]) + 1) / 200 + 9e-2}};

  //测量过程噪声偏差的方差
  Eigen::MatrixXd R = R_dig.asDiagonal();

  // 定义非线性转换函数h: x -> z
  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    Eigen::VectorXd xyz = h_armor_xyz(x, id);
    Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    return {ypd[0], ypd[1], ypd[2], angle};
  };

  // 防止夹角求差出现异常值
  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    c[1] = tools::limit_rad(c[1]);
    c[3] = tools::limit_rad(c[3]);
    return c;
  };

  const Eigen::VectorXd & ypd = armor.ypd_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};  //获得观测量

  ekf_.update(z, H, R, h, z_subtract);
}

Eigen::VectorXd Target::ekf_x() const { return ekf_.x; }

const tools::ExtendedKalmanFilter & Target::ekf() const { return ekf_; }

int Target::armor_count() const { return armor_num_; }

std::optional<OutpostState> Target::outpost_state() const
{
  if (!is_outpost()) return std::nullopt;

  OutpostState state;
  state.center = {ekf_.x[0], ekf_.x[2], ekf_.x[4]};
  state.velocity = {ekf_.x[1], ekf_.x[3], ekf_.x[5]};
  state.yaw = ekf_.x[6];
  state.vyaw = ekf_.x[7];
  state.radius = ekf_.x[8];
  state.dz = {ekf_.x[9], ekf_.x[10], ekf_.x[11]};
  return state;
}

std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
{
  if (const auto state = outpost_state()) {
    const auto armors = state->armor_xyza_list();
    return {armors.begin(), armors.end()};
  }

  std::vector<Eigen::Vector4d> _armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

bool Target::diverged() const
{
  if (const auto state = outpost_state()) {
    const bool dz_ok = std::all_of(state->dz.begin(), state->dz.end(), [](double dz) {
      return std::isfinite(dz);
    });
    if (state->radius_valid(radius_min_, radius_max_) && dz_ok) return false;

    tools::logger()->debug(
      "[Target] Outpost r={:.3f}, dz=[{:.3f}, {:.3f}, {:.3f}]", state->radius, state->dz[0],
      state->dz[1], state->dz[2]);
    return true;
  }

  auto r_ok = ekf_.x[8] > 0.05 && ekf_.x[8] < 0.5;
  auto l_ok = ekf_.x[8] + ekf_.x[9] > 0.05 && ekf_.x[8] + ekf_.x[9] < 0.5;

  if (r_ok && l_ok) return false;

  tools::logger()->debug("[Target] r={:.3f}, l={:.3f}", ekf_.x[8], ekf_.x[9]);
  return true;
}

bool Target::convergened()
{
  if (this->name != ArmorName::outpost && update_count_ > 3 && !this->diverged()) {
    is_converged_ = true;
  }

  //前哨站特殊判断
  if (this->name == ArmorName::outpost && update_count_ > 10 && !this->diverged()) {
    is_converged_ = true;
  }

  return is_converged_;
}

// 计算出装甲板中心的坐标（考虑长短轴）
Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  if (is_outpost()) {
    OutpostState state;
    state.center = {x[0], x[2], x[4]};
    state.velocity = {x[1], x[3], x[5]};
    state.yaw = x[6];
    state.vyaw = x[7];
    state.radius = x[8];
    state.dz = {x[9], x[10], x[11]};
    return state.armor_xyza(id).head(3);
  }

  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto armor_x = x[0] - r * std::cos(angle);
  auto armor_y = x[2] - r * std::sin(angle);
  auto armor_z = (use_l_h) ? x[4] + x[10] : x[4];

  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto dx_da = r * std::sin(angle);
  auto dy_da = -r * std::cos(angle);

  auto dx_dr = -std::cos(angle);
  auto dy_dr = -std::sin(angle);
  auto dx_dl = (use_l_h) ? -std::cos(angle) : 0.0;
  auto dy_dl = (use_l_h) ? -std::sin(angle) : 0.0;

  auto dz_dh = (use_l_h) ? 1.0 : 0.0;

  Eigen::MatrixXd H_armor_xyza = Eigen::MatrixXd::Zero(4, x.size());
  H_armor_xyza(0, 0) = 1;
  H_armor_xyza(0, 6) = dx_da;
  H_armor_xyza(0, 8) = dx_dr;
  H_armor_xyza(1, 2) = 1;
  H_armor_xyza(1, 6) = dy_da;
  H_armor_xyza(1, 8) = dy_dr;
  H_armor_xyza(2, 4) = 1;
  H_armor_xyza(3, 6) = 1;

  if (is_outpost()) {
    H_armor_xyza(2, 9 + id) = 1;
  } else {
    H_armor_xyza(0, 9) = dx_dl;
    H_armor_xyza(1, 9) = dy_dl;
    H_armor_xyza(2, 10) = dz_dh;
  }

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
    {                0,                 0,                 0, 1}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

bool Target::checkinit() { return isinit; }

bool Target::is_outpost() const { return name == ArmorName::outpost && armor_num_ == 3; }

}  // namespace auto_aim
