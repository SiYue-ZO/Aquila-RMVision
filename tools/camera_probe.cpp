#include "io/camera.hpp"
#include <yaml-cpp/yaml.h>
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <iostream>
#include <stdexcept>

int main(int argc, char ** argv) {
  try {
    std::string config, output;
    int frames = 10, timeout_s = 10;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        std::cout << "camera_probe [runtime.yaml] [--frames N] [--timeout seconds] [--output image.png]\n"
                     "Without a configuration, enumerate USB cameras without opening them.\n";
        return 0;
      }
      if (arg == "--frames" || arg == "--timeout" || arg == "--output") {
        if (++i >= argc) throw std::invalid_argument("Missing option value");
        if (arg == "--frames") frames = std::stoi(argv[i]);
        else if (arg == "--timeout") timeout_s = std::stoi(argv[i]);
        else output = argv[i];
      } else if (config.empty() && !arg.empty() && arg[0] != '-') config = arg;
      else throw std::invalid_argument("Unknown argument: " + arg);
    }
    if (frames <= 0 || timeout_s <= 0) throw std::invalid_argument("Counts and timeouts must be positive");
    YAML::Emitter result;
    result << YAML::BeginMap << YAML::Key << "sdk_version" << YAML::Value << io::Camera::sdkVersion();
    const auto devices = io::Camera::enumerate();
    result << YAML::Key << "devices" << YAML::Value << YAML::BeginSeq;
    for (const auto & device : devices)
      result << YAML::BeginMap << YAML::Key << "model" << YAML::Value << device.model
             << YAML::Key << "sn" << YAML::Value << device.serial << YAML::EndMap;
    result << YAML::EndSeq;
    if (config.empty()) {
      result << YAML::EndMap;
      std::cout << result.c_str() << '\n';
      return devices.empty() ? 2 : 0;
    }
    io::Camera camera(config);
    io::CameraFrame frame;
    int received = 0;
    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + std::chrono::seconds(timeout_s);
    while (received < frames && std::chrono::steady_clock::now() < deadline)
      if (camera.readFrame(frame, std::chrono::milliseconds(200))) ++received;
    camera.stop();
    const auto status = camera.status();
    if (received < frames) throw std::runtime_error("Frame probe timed out: " + status.error);
    if (!output.empty() && !cv::imwrite(output, io::Camera::toBgr(frame)))
      throw std::runtime_error("Failed to write probe image");
    result << YAML::Key << "capture" << YAML::Value << YAML::BeginMap
           << YAML::Key << "model" << YAML::Value << status.model
           << YAML::Key << "sn" << YAML::Value << status.serial
           << YAML::Key << "width" << YAML::Value << frame.raw8.cols
           << YAML::Key << "height" << YAML::Value << frame.raw8.rows
           << YAML::Key << "stride_bytes" << YAML::Value << frame.raw8.step[0]
           << YAML::Key << "bayer" << YAML::Value << io::bayerName(frame.bayer)
           << YAML::Key << "exposure_us" << YAML::Value << frame.exposure_us
           << YAML::Key << "device_ticks" << YAML::Value << frame.device_ticks
           << YAML::Key << "timestamp_source" << YAML::Value << frame.timestamp_source
           << YAML::Key << "grab_strategy" << YAML::Value << status.grab_strategy
           << YAML::Key << "frames" << YAML::Value << received
           << YAML::Key << "application_overwrites" << YAML::Value << status.overwritten
           << YAML::Key << "capture_seconds" << YAML::Value
           << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
           << YAML::EndMap << YAML::EndMap;
    std::cout << result.c_str() << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "camera_probe: " << error.what() << '\n'; return 1;
  }
}
