#pragma once

#include "components/detector/detector.hpp"

#include <opencv2/core/utility.hpp>

#include <stdexcept>

namespace rmvision::runtime {

inline constexpr char detector_cli_keys[] =
    "{detector | traditional | Detector backend: traditional or yolov5}"
    "{model | | Path to the YOLOv5 OpenVINO XML model}"
    "{device | CPU | OpenVINO device}"
    "{color | both | Armor color: both, red or blue}";

inline components::DetectorOptions readDetectorOptions(const cv::CommandLineParser& parser) {
    components::DetectorOptions options;
    options.backend = parser.get<std::string>("detector");
    options.model_path = parser.get<std::string>("model");
    options.device = parser.get<std::string>("device");
    const auto color = parser.get<std::string>("color");
    if (color == "red") {
        options.target_color = ArmorColor::red;
    } else if (color == "blue") {
        options.target_color = ArmorColor::blue;
    } else if (color != "both") {
        throw std::invalid_argument("Invalid color: use both, red or blue");
    }
    return options;
}

}  // namespace rmvision::runtime
