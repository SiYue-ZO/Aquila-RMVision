#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <string>

#include "armor.hpp"
#include "solver.hpp"
#include "target.hpp"

namespace auto_aim
{
class Tracker
{
public:
  Tracker(const std::string & config_path, Solver & solver);

  std::string state() const;

  /// 逐帧耗时剖析（累计；供主程序打印）。关键看 solve_ms —— 它内部是
  /// Solver::solve（solvePnP + 140 轮 optimize_yaw 搜索），历史上是 track 的主要成本。
  struct TrackerStats
  {
    uint64_t frames = 0;
    double total_ms = 0.0;
    double sort_ms = 0.0;    // 两次 armors.sort（图像中心距离 + 优先级）
    double predict_ms = 0.0; // Target::predict（EKF 预测，11x11 动态矩阵）
    double solve_ms = 0.0;   // Solver::solve（含 optimize_yaw）
    double update_ms = 0.0;  // Target::update（EKF 更新：4 假设 + h_jacobian）
    double check_ms = 0.0;   // diverged / nis 收敛检查
    double copy_ms = 0.0;    // Target 拷进 std::list 返回
  };
  const TrackerStats & stats() const { return stats_; }
  void resetStats() { stats_ = TrackerStats{}; }

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    bool use_enemy_color = true);

  /// Update the real image geometry before tracking a stream with a different ROI.
  void set_image_size(cv::Size size);
  cv::Point2f image_center() const { return image_center_; }
  void reset();

private:
  Solver & solver_;
  Color enemy_color_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  double outpost_radius_;
  double outpost_radius_min_;
  double outpost_radius_max_;
  double outpost_center_z_variance_;
  double outpost_dz_variance_;
  std::string state_;
  cv::Point2f image_center_;
  Target target_;
  TrackerStats stats_;
  std::chrono::steady_clock::time_point last_timestamp_;

  void state_machine(bool found);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
