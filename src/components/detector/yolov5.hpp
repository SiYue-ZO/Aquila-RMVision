#pragma once

#include "components/detector/detector.hpp"

#include <openvino/openvino.hpp>

namespace rmvision::components {

class YOLOV5 final : public Detector {
public:
    YOLOV5(const std::string& model_path, ArmorColor target_color, const std::string& device);
    DetectionFrame detect(const ImageFrame& frame) override;

private:
    std::vector<Detection> parse(double scale, const cv::Mat& output, cv::Size image_size) const;

    ArmorColor target_color_;
    bool has_armor_classification_{true};
    ov::Core core_;
    ov::CompiledModel compiled_model_;
};

}  // namespace rmvision::components
