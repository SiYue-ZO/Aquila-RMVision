// Adapted from sp_vision_25, Copyright (c) 2025 TongjiSuperPower.
// See references/sp_vision_25-LICENSE.txt.
#include "components/detector/yolov5.hpp"

#include <opencv2/dnn/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <openvino/core/preprocess/pre_post_process.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rmvision::components {
namespace {

constexpr int input_size = 640;
constexpr int output_columns = 22;
constexpr float score_threshold = 0.7F;
constexpr float nms_threshold = 0.3F;
constexpr float min_confidence = 0.8F;

// IR 的类别顺序为哨兵、1–5 号、前哨站、基地、非装甲。
constexpr std::array<int, 9> target_ids{6, 1, 2, 3, 4, 5, 7, 0, 0};

}  // namespace

YOLOV5::YOLOV5(const std::string& model_path, ArmorColor target_color, const std::string& device)
    : target_color_(target_color) {
    try {
        auto model = core_.read_model(model_path);
        if (model->has_rt_info("rmvision", "armor_classification")) {
            has_armor_classification_ =
                model->get_rt_info<std::string>("rmvision", "armor_classification") != "placeholder";
        }
        ov::preprocess::PrePostProcessor preprocessor(model);
        auto& input = preprocessor.input();
        input.tensor()
            .set_element_type(ov::element::u8)
            .set_shape({1, input_size, input_size, 3})
            .set_layout("NHWC")
            .set_color_format(ov::preprocess::ColorFormat::BGR);
        input.model().set_layout("NCHW");
        input.preprocess()
            .convert_element_type(ov::element::f32)
            .convert_color(ov::preprocess::ColorFormat::RGB)
            .scale(255.0F);
        compiled_model_ = core_.compile_model(
            preprocessor.build(), device, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
    } catch (const ov::Exception& error) {
        throw std::runtime_error("Cannot initialize YOLOv5 model '" + model_path + "' on device '" +
                                 device + "': " + error.what());
    }
}

DetectionFrame YOLOV5::detect(const ImageFrame& frame) {
    DetectionFrame result{frame.sequence, frame.capture_time, {}};
    if (frame.image.empty()) {
        return result;
    }
    if (frame.image.type() != CV_8UC3 && frame.image.type() != CV_8UC4) {
        throw std::invalid_argument("YOLOv5 expects an 8-bit BGR or BGRA image");
    }

    cv::Mat bgr = frame.image;
    if (frame.image.type() == CV_8UC4) {
        cv::cvtColor(frame.image, bgr, cv::COLOR_BGRA2BGR);
    }
    const double scale = std::min(static_cast<double>(input_size) / bgr.cols,
                                  static_cast<double>(input_size) / bgr.rows);
    const int width = std::clamp(static_cast<int>(bgr.cols * scale), 1, input_size);
    const int height = std::clamp(static_cast<int>(bgr.rows * scale), 1, input_size);

    // 保持原版的左上对齐，坐标回到原图时仅需除以缩放比例。
    cv::Mat input = cv::Mat::zeros(input_size, input_size, CV_8UC3);
    cv::Mat resized = input(cv::Rect(0, 0, width, height));
    cv::resize(bgr, resized, resized.size());

    auto request = compiled_model_.create_infer_request();
    request.set_input_tensor(ov::Tensor(ov::element::u8, {1, input_size, input_size, 3}, input.data));
    request.infer();

    auto output = request.get_output_tensor();
    const auto shape = output.get_shape();
    if (output.get_element_type() != ov::element::f32 || shape.size() != 3 || shape[0] != 1 ||
        shape[1] > static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
        shape[2] != output_columns) {
        throw std::runtime_error("Expected YOLOv5 FP32 output [1, N, 22]");
    }
    const cv::Mat rows(static_cast<int>(shape[1]), output_columns, CV_32F, output.data<float>());
    result.detections = parse(scale, rows, bgr.size());
    return result;
}

std::vector<Detection> YOLOV5::parse(double scale, const cv::Mat& output, cv::Size image_size) const {
    std::vector<Detection> candidates;
    std::vector<cv::Rect2d> boxes;
    std::vector<float> scores;
    const cv::Rect2d image_bounds(0, 0, image_size.width, image_size.height);

    for (int row = 0; row < output.rows; ++row) {
        const auto* values = output.ptr<float>(row);
        const float score = 1.0F / (1.0F + std::exp(-values[8]));
        if (!std::isfinite(score) || score < score_threshold) {
            continue;
        }
        cv::Point color_id;
        cv::minMaxLoc(output.row(row).colRange(9, 13), nullptr, nullptr, nullptr, &color_id);
        if (color_id.x < 0) {
            continue;
        }

        Detection candidate;
        // 占位类别的模型仍可输出装甲位置与颜色，类别编号和大小留为未知。
        if (has_armor_classification_) {
            cv::Point class_id;
            cv::minMaxLoc(output.row(row).colRange(13, output_columns), nullptr, nullptr, nullptr, &class_id);
            if (class_id.x < 0) {
                continue;
            }
            candidate.target_id = target_ids[class_id.x];
            candidate.armor_type = class_id.x == 1 ? ArmorType::big : ArmorType::small;
        }
        // 模型按左上、左下、右下、右上输出，消息约定为左上、右上、右下、左下。
        constexpr std::array<int, 4> corner_offsets{0, 6, 4, 2};
        for (std::size_t i = 0; i < corner_offsets.size(); ++i) {
            const int offset = corner_offsets[i];
            candidate.corners[i] = {static_cast<float>(values[offset] / scale),
                                    static_cast<float>(values[offset + 1] / scale)};
        }
        if (!std::all_of(candidate.corners.begin(), candidate.corners.end(), [](cv::Point2f point) {
                return std::isfinite(point.x) && std::isfinite(point.y);
            })) {
            continue;
        }

        const auto [left, right] = std::minmax_element(candidate.corners.begin(), candidate.corners.end(),
            [](cv::Point2f a, cv::Point2f b) { return a.x < b.x; });
        const auto [top, bottom] = std::minmax_element(candidate.corners.begin(), candidate.corners.end(),
            [](cv::Point2f a, cv::Point2f b) { return a.y < b.y; });
        const cv::Rect2d box(std::trunc(left->x), std::trunc(top->y),
                             std::trunc(static_cast<double>(right->x) - left->x),
                             std::trunc(static_cast<double>(bottom->y) - top->y));
        candidate.bounding_box = cv::Rect(box & image_bounds);
        if (candidate.bounding_box.empty()) {
            continue;
        }
        candidate.confidence = score;
        candidate.color = color_id.x == 0 ? ArmorColor::blue
                        : color_id.x == 1 ? ArmorColor::red : ArmorColor::unknown;
        candidates.push_back(candidate);
        boxes.push_back(box);
        scores.push_back(score);
    }

    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, scores, score_threshold, nms_threshold, indices);
    std::vector<Detection> detections;
    detections.reserve(indices.size());
    for (const int index : indices) {
        const auto& candidate = candidates[index];
        if ((has_armor_classification_ && candidate.target_id == 0) || candidate.confidence <= min_confidence ||
            candidate.color == ArmorColor::unknown ||
            (target_color_ != ArmorColor::unknown && candidate.color != target_color_)) {
            continue;
        }
        detections.push_back(candidate);
    }
    return detections;
}

}  // namespace rmvision::components
