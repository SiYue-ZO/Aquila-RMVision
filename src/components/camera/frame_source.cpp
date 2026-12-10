#include "components/camera/frame_source.hpp"

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include <filesystem>
#include <stdexcept>
#include <utility>

namespace rmvision::components {
namespace {

class VideoFrameSource final : public FrameSource {
public:
    explicit VideoFrameSource(const std::string& path) {
        if (!std::filesystem::is_regular_file(path) || !capture_.open(path)) {
            throw std::runtime_error("Cannot open video: " + path);
        }
    }

    std::optional<ImageFrame> next() override {
        cv::Mat image;
        if (!capture_.read(image) || image.empty()) {
            if (sequence_ == 0) {
                throw std::runtime_error("Input video did not produce any decoded frames");
            }
            return std::nullopt;
        }
        return ImageFrame{sequence_++, std::move(image), std::chrono::steady_clock::now()};
    }

private:
    cv::VideoCapture capture_;
    std::uint64_t sequence_{};
};

}  // namespace

std::optional<ImageFrame> DemoFrameSource::next() {
    if (next_frame_ >= frame_count_) {
        return std::nullopt;
    }

    ImageFrame frame;
    frame.sequence = static_cast<std::uint64_t>(next_frame_);
    frame.capture_time = std::chrono::steady_clock::now();
    frame.image = cv::Mat(480, 640, CV_8UC3, cv::Scalar(20, 20, 20));

    ++next_frame_;
    return frame;
}

std::unique_ptr<FrameSource> openVideoFrameSource(const std::string& path) {
    return std::make_unique<VideoFrameSource>(path);
}

#ifndef RMVISION_ENABLE_HIKROBOT
std::unique_ptr<FrameSource> openHikrobotFrameSource(int) {
    throw std::runtime_error("Hikrobot support is unavailable. Configure with -DRMVISION_ENABLE_HIKROBOT=ON.");
}
#endif

}  // namespace rmvision::components
