#include "calibration/common.hpp"
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <opencv2/core/eigen.hpp>
#include <iostream>

int main(int argc, char ** argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "--help") {
      std::cout << "calibrate_handeye <image-directory> <runtime.yaml> [calibration_board.yaml]\n"
                   "Requires paired numbered .txt files containing real normalized WXYZ poses.\n"
                   "No MCU adapter is implemented; intrinsic capture does not create these files.\n"; return 0;
    }
    if (argc < 3 || argc > 4) throw std::invalid_argument("Usage: calibrate_handeye images runtime.yaml [board.yaml]");
    const std::string directory = argv[1];
    const auto runtime = YAML::LoadFile(argv[2]);
    const std::string board_file = argc == 4 ? argv[3] : "configs/calibration_board.yaml";
    const calibration::Board board(board_file);
    const auto capture = calibration::checkCapture(runtime, directory, board_file);
    calibration::checkIntrinsics(runtime, capture);
    const auto camera_data = calibration::vectorOf(runtime, "camera_matrix", 9);
    const auto distortion_data = calibration::vectorOf(runtime, "distort_coeffs", 5);
    const auto imu_data = calibration::vectorOf(runtime, "R_gimbal2imubody", 9);
    const Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R_body(imu_data.data());
    if ((R_body * R_body.transpose() - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
        std::abs(R_body.determinant() - 1) > 1e-5)
      throw std::runtime_error("R_gimbal2imubody is not a proper rotation");
    const cv::Mat K(3, 3, CV_64F, const_cast<double *>(camera_data.data()));
    const cv::Mat distortion(distortion_data);
    if (K.at<double>(0, 0) <= 0 || K.at<double>(1, 1) <= 0)
      throw std::runtime_error("Intrinsics must be calibrated before handeye");
    std::vector<cv::Mat> R_gimbal, t_gimbal, r_board, t_board;
    std::vector<Eigen::Vector3d> rotation_axes;
    Eigen::Quaterniond first;
    cv::Size size;
    for (const auto & path : calibration::images(directory)) {
      std::ifstream pose(path.parent_path() / (path.stem().string() + ".txt"));
      double w = 0, x = 0, y = 0, z = 0;
      if (!(pose >> w >> x >> y >> z)) throw std::runtime_error("Missing/invalid real pose for " + path.string());
      Eigen::Quaterniond q(w, x, y, z);
      if (!q.coeffs().allFinite() || std::abs(q.norm() - 1.0) > 0.05)
        throw std::runtime_error("Invalid quaternion for " + path.string());
      q.normalize();
      const auto image = cv::imread(path.string());
      if (image.empty()) throw std::runtime_error("Cannot read " + path.string());
      calibration::checkGeometry(runtime, image.size());
      calibration::checkImageGeometry(capture, image.size());
      if (size.area() && size != image.size()) throw std::runtime_error("Mixed calibration image sizes");
      size = image.size();
      std::vector<cv::Point2f> corners;
      if (!board.detect(image, corners)) continue;
      cv::Mat r, t;
      if (!cv::solvePnP(board.points(), corners, K, distortion, r, t, false, cv::SOLVEPNP_IPPE)) continue;
      std::vector<cv::Point2f> reprojection;
      cv::projectPoints(board.points(), r, t, K, distortion, reprojection);
      double error = 0;
      for (size_t i = 0; i < corners.size(); ++i) error += cv::norm(corners[i] - reprojection[i]);
      if (error / corners.size() >= 1.0) continue;
      const Eigen::Matrix3d rotation = R_body.transpose() * q.toRotationMatrix() * R_body;
      cv::Mat R; cv::eigen2cv(rotation, R);
      if (R_gimbal.empty()) first = q;
      const Eigen::AngleAxisd delta(first.conjugate() * q);
      rotation_axes.push_back(delta.axis() * delta.angle());
      R_gimbal.push_back(R); t_gimbal.push_back(cv::Mat::zeros(3, 1, CV_64F));
      r_board.push_back(r); t_board.push_back(t);
    }
    if (R_gimbal.size() < 6) throw std::runtime_error("Need at least 6 paired, usable image/pose samples");
    Eigen::Matrix3d spread = Eigen::Matrix3d::Zero();
    for (const auto & v : rotation_axes) spread += v * v.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> diversity(spread);
    if (diversity.eigenvalues()[1] < 0.01)
      throw std::runtime_error("Insufficient rotation diversity: move about at least two axes");
    cv::Mat R_camera, t_camera;
    cv::calibrateHandEye(R_gimbal, t_gimbal, r_board, t_board, R_camera, t_camera);
    t_camera /= 1000.0;
    if (!cv::checkRange(R_camera) || !cv::checkRange(t_camera) ||
        std::abs(cv::determinant(R_camera) - 1.0) > 1e-4 ||
        cv::norm(R_camera * R_camera.t() - cv::Mat::eye(3, 3, CV_64F)) > 1e-4)
      throw std::runtime_error("Handeye returned invalid rotation/translation");
    YAML::Emitter result;
    auto candidate = YAML::Clone(runtime["calibration"]);
    candidate["enabled"] = false;
    result << YAML::BeginMap << YAML::Comment("Candidate only: inspect installation and independent reprojection")
           << YAML::Key << "R_camera2gimbal" << YAML::Value << YAML::Flow << calibration::values(R_camera)
           << YAML::Key << "t_camera2gimbal" << YAML::Value << YAML::Flow << calibration::values(t_camera)
           << YAML::Key << "calibration" << YAML::Value << candidate
           << YAML::Key << "calibration_capture" << YAML::Value << capture
           << YAML::Key << "usable_pairs" << YAML::Value << R_gimbal.size() << YAML::EndMap;
    std::cout << result.c_str() << '\n'; return 0;
  } catch (const std::exception & error) {
    std::cerr << "calibrate_handeye: " << error.what() << '\n'; return 1;
  }
}
