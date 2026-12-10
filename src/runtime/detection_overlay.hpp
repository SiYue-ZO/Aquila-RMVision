#pragma once

#include "utils/messages.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <string>
#include <vector>

namespace rmvision::runtime {

inline const char* armorTypeName(ArmorType type) {
    switch (type) {
        case ArmorType::small: return "small";
        case ArmorType::big: return "big";
        case ArmorType::unknown: return "unknown";
    }
    return "unknown";
}

inline void drawDetectionOverlay(cv::Mat& image, const DetectionFrame& result, double elapsed_ms,
                                 const std::string& extra_status = {}) {
    const auto header = cv::format("frame=%llu  armors=%zu  detector=%.2f ms",
        static_cast<unsigned long long>(result.source_sequence), result.detections.size(), elapsed_ms);
    const auto draw_status = [&image](const std::string& status, int y) {
        cv::putText(image, status, {20, y}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    {0, 0, 0}, 4, cv::LINE_AA);
        cv::putText(image, status, {20, y}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    {0, 255, 255}, 2, cv::LINE_AA);
    };
    draw_status(header, 36);
    if (!extra_status.empty()) {
        draw_status(extra_status, 62);
    }
    const int label_min_y = extra_status.empty() ? 60 : 86;
    for (std::size_t i = 0; i < result.detections.size(); ++i) {
        const auto& armor = result.detections[i];
        const bool red = armor.color == ArmorColor::red;
        const auto color = red ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 160, 0);
        std::vector<cv::Point> polygon;
        for (const auto& corner : armor.corners) {
            polygon.emplace_back(corner);
            cv::circle(image, corner, 3, {0, 255, 255}, cv::FILLED, cv::LINE_AA);
        }
        cv::polylines(image, polygon, true, color, 2, cv::LINE_AA);
        const auto id_label = armor.target_id != 0 ? cv::format(" id=%d", armor.target_id) : "";
        const auto label = cv::format("#%zu %s %s %.2f", i + 1, red ? "red" : "blue",
            armorTypeName(armor.armor_type), armor.confidence) + id_label;
        const cv::Point origin(std::max(0, armor.bounding_box.x),
                               std::max(label_min_y, armor.bounding_box.y - 8));
        cv::putText(image, label, origin, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                    {0, 0, 0}, 3, cv::LINE_AA);
        cv::putText(image, label, origin, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                    color, 1, cv::LINE_AA);
    }
}

}  // namespace rmvision::runtime
