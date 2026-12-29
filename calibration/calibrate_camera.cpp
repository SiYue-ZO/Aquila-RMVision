#include "calibration/common.hpp"
#include <iostream>

int main(int argc, char ** argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "--help") {
      std::cout << "calibrate_camera <image-directory> <runtime.yaml> [calibration_board.yaml]\n"
                   "Prints a YAML candidate; does not modify the runtime configuration.\n"; return 0;
    }
    if (argc < 3 || argc > 4) throw std::invalid_argument("Usage: calibrate_camera images runtime.yaml [board.yaml]");
    const std::string directory = argv[1];
    const auto runtime = YAML::LoadFile(argv[2]);
    const std::string board_file = argc == 4 ? argv[3] : "configs/calibration_board.yaml";
    const calibration::Board board(board_file);
    const auto metadata = calibration::checkCapture(runtime, directory, board_file);
    std::vector<std::vector<cv::Point3f>> objects;
    std::vector<std::vector<cv::Point2f>> pixels;
    cv::Size size;
    for (const auto & path : calibration::images(directory)) {
      const auto image = cv::imread(path.string());
      if (image.empty()) throw std::runtime_error("Cannot read " + path.string());
      calibration::checkGeometry(runtime, image.size());
      calibration::checkImageGeometry(metadata, image.size());
      if (size.area() && image.size() != size) throw std::runtime_error("Mixed calibration image sizes");
      size = image.size();
      std::vector<cv::Point2f> corners;
      if (!board.detect(image, corners)) { std::cerr << "board not found: " << path << '\n'; continue; }
      const bool duplicate = std::any_of(pixels.begin(), pixels.end(), [&](const auto & previous) {
        return previous.size() == corners.size() &&
            cv::norm(previous, corners, cv::NORM_L2) / std::sqrt(corners.size()) < 2.0;
      });
      if (duplicate) { std::cerr << "duplicate board pose: " << path << '\n'; continue; }
      objects.push_back(board.points()); pixels.push_back(std::move(corners));
    }
    if (objects.size() < 6) throw std::runtime_error("Need at least 6 usable board images from diverse positions");
    cv::Mat K, distortion;
    std::vector<cv::Mat> rotations, translations;
    const double rms = cv::calibrateCamera(objects, pixels, size, K, distortion, rotations, translations,
        cv::CALIB_FIX_K3, {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-10});
    if (!cv::checkRange(K) || !cv::checkRange(distortion) || !std::isfinite(rms) || rms >= 1.0)
      throw std::runtime_error("Invalid calibration or RMS reprojection error >= 1 pixel");
    if (K.at<double>(0, 0) <= 0 || K.at<double>(1, 1) <= 0)
      throw std::runtime_error("Nonpositive focal length");
    if (K.at<double>(0, 2) < 0 || K.at<double>(0, 2) >= size.width ||
        K.at<double>(1, 2) < 0 || K.at<double>(1, 2) >= size.height)
      throw std::runtime_error("Calibration principal point is outside the image");
    YAML::Node candidate;
    candidate["enabled"] = false;
    candidate["intrinsics_validated"] = false;
    candidate["camera_sn"] = metadata["actual_sn"];
    for (const std::string key : {"width", "height", "bayer", "offset_x", "offset_y", "flip"})
      candidate[key] = metadata[key];
    YAML::Emitter result;
    result << YAML::BeginMap << YAML::Comment("Candidate only: validate independent images before applying")
           << YAML::Key << "camera_matrix" << YAML::Value << YAML::Flow << calibration::values(K)
           << YAML::Key << "distort_coeffs" << YAML::Value << YAML::Flow << calibration::values(distortion)
           << YAML::Key << "calibration" << YAML::Value << candidate
           << YAML::Key << "calibration_capture" << YAML::Value << metadata
           << YAML::Key << "reprojection_rms_px" << YAML::Value << rms
           << YAML::Key << "usable_images" << YAML::Value << objects.size() << YAML::EndMap;
    std::cout << result.c_str() << '\n'; return 0;
  } catch (const std::exception & error) {
    std::cerr << "calibrate_camera: " << error.what() << '\n'; return 1;
  }
}
