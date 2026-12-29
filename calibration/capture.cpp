#include "calibration/common.hpp"
#include "io/camera.hpp"

#include <chrono>
#include <csignal>
#include <iostream>
#include <optional>

namespace { volatile std::sig_atomic_t quit = 0; void signalQuit(int) { quit = 1; } }

int main(int argc, char ** argv) {
  try {
    std::string runtime_file = "configs/auto_aim.yaml";
    std::string board_file = "configs/calibration_board.yaml", output = "records/calibration";
    int timeout_s = 120;
    std::optional<int> requested_frames;
    std::optional<double> requested_interval, requested_motion;
    bool positional = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        std::cout << "capture [runtime.yaml] --board board.yaml --output directory [--frames N] [--timeout 120]\n"
                     "--interval seconds and --min-motion pixels override board YAML capture defaults.\n"
                     "Headless intrinsic-image acquisition; move the board between captures.\n"
                     "--handeye is unavailable until a real, timestamped MCU pose adapter exists.\n";
        return 0;
      }
      if (arg == "--handeye")
        throw std::runtime_error("Handeye capture requires a real synchronized pose source; MCU integration is not implemented");
      if (arg == "--auto" || arg == "-a") continue;  // Always headless.
      if (arg == "--board" || arg == "--output" || arg == "-o" || arg == "--frames" ||
          arg == "--timeout" || arg == "--interval" || arg == "--min-motion" || arg == "--config" || arg == "-c") {
        if (++i >= argc) throw std::invalid_argument("Missing argument value");
        if (arg == "--board") board_file = argv[i];
        else if (arg == "--output" || arg == "-o") output = argv[i];
        else if (arg == "--frames") requested_frames = std::stoi(argv[i]);
        else if (arg == "--timeout") timeout_s = std::stoi(argv[i]);
        else if (arg == "--interval") requested_interval = std::stod(argv[i]);
        else if (arg == "--min-motion") requested_motion = std::stod(argv[i]);
        else runtime_file = argv[i];
      } else if (!positional && !arg.empty() && arg[0] != '-') {
        runtime_file = arg; positional = true;
      } else throw std::invalid_argument("Unknown argument: " + arg);
    }
    const calibration::Board board(board_file);
    const int frames = requested_frames.value_or(board.frames);
    const double interval_s = requested_interval.value_or(board.interval_s);
    const double min_motion_px = requested_motion.value_or(board.min_motion_px);
    if (frames < 6 || timeout_s < 1 || !std::isfinite(interval_s) || interval_s < 0.1 ||
        !std::isfinite(min_motion_px) || min_motion_px <= 0)
      throw std::invalid_argument("Need >=6 frames and positive timeout/interval/motion threshold");
    const auto runtime = YAML::LoadFile(runtime_file);
    const std::filesystem::path directory(output);
    if (std::filesystem::exists(directory) && !std::filesystem::is_empty(directory))
      throw std::runtime_error("Output directory must be empty; old calibration samples are never overwritten");
    std::filesystem::create_directories(directory);
    std::signal(SIGINT, signalQuit); std::signal(SIGTERM, signalQuit);
    // This program only consumes the camera. There is no fake identity IMU and
    // no automatically generated .txt quaternion file for intrinsic captures.
    io::Camera camera(runtime_file);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(timeout_s);
    auto last_saved = std::chrono::steady_clock::time_point{};
    std::vector<cv::Point2f> last_corners;
    cv::Size locked_size;
    std::string locked_sn;
    io::BayerPattern locked_bayer = io::BayerPattern::RGGB;
    int locked_x = 0, locked_y = 0;
    uint64_t saved_frame_id = 0, saved_ticks = 0;
    cv::Mat saved_image;
    int count = 0;
    while (!quit && count < frames && std::chrono::steady_clock::now() < deadline) {
      io::CameraFrame frame;
      if (!camera.readFrame(frame, std::chrono::milliseconds(200))) continue;
      calibration::checkGeometry(runtime, frame.raw8.size());
      if (locked_size.area() && locked_size != frame.raw8.size())
        throw std::runtime_error("Camera resolution changed during capture");
      if (!locked_sn.empty() && locked_sn != frame.camera_sn)
        throw std::runtime_error("Camera identity changed during capture");
      if (!locked_sn.empty() && (locked_bayer != frame.bayer || locked_x != frame.offset_x || locked_y != frame.offset_y))
        throw std::runtime_error("Camera CFA/ROI changed during capture");
      if (count && frame.frame_id == saved_frame_id && frame.device_ticks == saved_ticks) continue;
      if (std::chrono::duration<double>(frame.timestamp - last_saved).count() < interval_s) continue;
      const cv::Mat image = io::Camera::toBgr(frame);
      std::vector<cv::Point2f> corners;
      if (!board.detect(image, corners)) continue;
      double movement = 0;
      if (!last_corners.empty())
        for (size_t i = 0; i < corners.size(); ++i) movement = std::max(movement, cv::norm(corners[i] - last_corners[i]));
      if (!last_corners.empty() && movement < min_motion_px) continue;
      if (!saved_image.empty() && cv::norm(image, saved_image, cv::NORM_INF) == 0) continue;
      if (count == 0) {
        const auto status = camera.status();
        YAML::Emitter metadata;
        metadata << YAML::BeginMap << YAML::Key << "camera" << YAML::Value << runtime["camera"]
                 << YAML::Key << "actual_sn" << YAML::Value << frame.camera_sn
                 << YAML::Key << "model" << YAML::Value << status.model
                 << YAML::Key << "width" << YAML::Value << image.cols
                 << YAML::Key << "height" << YAML::Value << image.rows
                 << YAML::Key << "bayer" << YAML::Value << io::bayerName(frame.bayer)
                 << YAML::Key << "offset_x" << YAML::Value << frame.offset_x
                 << YAML::Key << "offset_y" << YAML::Value << frame.offset_y
                 << YAML::Key << "flip" << YAML::Value << status.flip
                 << YAML::Key << "timestamp_source" << YAML::Value << frame.timestamp_source
                 << YAML::Key << "board" << YAML::Value << YAML::LoadFile(board_file)
                 << YAML::Key << "capture_mode" << YAML::Value << "intrinsics" << YAML::EndMap;
        std::ofstream meta(directory / "camera.yaml");
        meta << metadata.c_str() << '\n';
        if (!meta) throw std::runtime_error("Could not save capture metadata");
      }
      const auto index = std::to_string(count + 1);
      if (!cv::imwrite((directory / (index + ".png")).string(), image))
        throw std::runtime_error("Could not save calibration image");
      YAML::Emitter sample;
      sample << YAML::BeginMap << YAML::Key << "frame_id" << YAML::Value << frame.frame_id
             << YAML::Key << "host_receive_seconds" << YAML::Value
             << std::chrono::duration<double>(frame.timestamp.time_since_epoch()).count()
             << YAML::Key << "device_ticks" << YAML::Value << frame.device_ticks
             << YAML::Key << "exposure_us" << YAML::Value << frame.exposure_us << YAML::EndMap;
      std::ofstream sample_file(directory / (index + ".yaml"));
      sample_file << sample.c_str() << '\n';
      if (!sample_file) throw std::runtime_error("Could not save frame metadata");
      locked_size = image.size(); locked_sn = frame.camera_sn;
      locked_bayer = frame.bayer; locked_x = frame.offset_x; locked_y = frame.offset_y;
      saved_frame_id = frame.frame_id; saved_ticks = frame.device_ticks; saved_image = image;
      last_corners = std::move(corners); last_saved = frame.timestamp;
      std::cout << "saved " << ++count << '/' << frames << '\n';
    }
    camera.stop();
    if (count != frames) throw std::runtime_error("Capture incomplete: saved " + std::to_string(count) +
        "/" + std::to_string(frames) + "; camera: " + camera.status().error);
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "capture: " << error.what() << '\n'; return 1;
  }
}
