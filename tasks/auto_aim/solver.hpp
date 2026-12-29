#ifndef AUTO_AIM__SOLVER_HPP
#define AUTO_AIM__SOLVER_HPP

#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <chrono>
#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>

#include "armor.hpp"

namespace auto_aim
{
class Solver
{
public:
  explicit Solver(const std::string & config_path);

  Eigen::Matrix3d R_gimbal2world() const;

  void set_R_gimbal2world(const Eigen::Quaterniond & q);
  // 下位机直接发度数，这里内部做 deg→rad 后构建旋转矩阵
  void set_R_gimbal2world(double yaw, double pitch, double roll);

  void solve(Armor & armor) const;

  /// 求解耗时剖析（累计；供 tracker/主程序打印，不参与判定）
  struct SolveStats
  {
    uint64_t calls = 0;
    double pnp_ms = 0.0;   // cv::solvePnP(IPPE) + 姿态/坐标换算
    double yaw_ms = 0.0;   // optimize_yaw（140 轮 Rodrigues + projectPoints）
    double average_yaw_ms() const { return calls ? yaw_ms / calls : 0.0; }
    double average_pnp_ms() const { return calls ? pnp_ms / calls : 0.0; }
  };
  const SolveStats & solveStats() const { return solve_stats_; }
  void resetSolveStats() const { solve_stats_ = SolveStats{}; }

  std::vector<cv::Point2f> reproject_armor(
    const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const;

  double oupost_reprojection_error(Armor armor, const double & picth);

  std::vector<cv::Point2f> world2pixel(const std::vector<cv::Point3f> & worldPoints);

private:
  cv::Mat camera_matrix_;
  cv::Mat distort_coeffs_;
  Eigen::Matrix3d R_gimbal2imubody_;
  Eigen::Matrix3d R_camera2gimbal_;
  Eigen::Vector3d t_camera2gimbal_;
  Eigen::Matrix3d R_gimbal2world_;
  mutable SolveStats solve_stats_;  // solve() 是 const，累计量用 mutable

  void optimize_yaw(Armor & armor) const;

  double armor_reprojection_error(const Armor & armor, double yaw, const double & inclined) const;
  double SJTU_cost(
    const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
    const double & inclined) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__SOLVER_HPP