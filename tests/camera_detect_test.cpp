#include "components/camera/frame_source.hpp"
#include "runtime/detection_overlay.hpp"
#include "runtime/detector_cli.hpp"

#include <opencv2/highgui.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

using Clock = std::chrono::steady_clock;
constexpr char window_name[] = "Aquila detector preview";
static_assert(std::atomic_bool::is_always_lock_free);
std::atomic_bool stop_requested{false};

void requestStop(int) noexcept {
    stop_requested.store(true, std::memory_order_relaxed);
}

void preview(rmvision::components::FrameSource& source, rmvision::components::Detector& detector,
             const std::string& backend, bool show) {
    if (show) {
        cv::namedWindow(window_name, cv::WINDOW_NORMAL);
    }
    const auto started = Clock::now();
    std::size_t processed = 0;
    std::size_t detected_frames = 0;
    std::size_t detections = 0;
    double detector_total_ms = 0.0;
    while (!stop_requested.load(std::memory_order_relaxed)) {
        auto frame = source.next();
        if (!frame) {
            break;
        }
        const auto before_detect = Clock::now();
        const auto result = detector.detect(*frame);
        const auto after_detect = Clock::now();
        const double detector_ms = std::chrono::duration<double, std::milli>(after_detect - before_detect).count();
        detector_total_ms += detector_ms;
        ++processed;
        detected_frames += !result.detections.empty();
        detections += result.detections.size();

        if (show) {
            const double seconds = std::chrono::duration<double>(after_detect - started).count();
            const double fps = seconds > 0.0 ? processed / seconds : 0.0;
            rmvision::runtime::drawDetectionOverlay(
                frame->image, result, detector_ms, cv::format("%s  %.1f FPS", backend.c_str(), fps));
            cv::imshow(window_name, frame->image);
            const int key = cv::waitKey(1);
            if (key == 'q' || key == 'Q' || key == 27 || cv::getWindowProperty(window_name, cv::WND_PROP_VISIBLE) <= 0) {
                break;
            }
        }
    }
    const double seconds = std::chrono::duration<double>(Clock::now() - started).count();
    if (show) {
        cv::destroyAllWindows();
    }
    std::cout << std::fixed << std::setprecision(3)
              << "detector=" << backend << " processed_frames=" << processed
              << " detected_frames=" << detected_frames << " total_detections=" << detections
              << " detector_mean_ms=" << (processed > 0 ? detector_total_ms / processed : 0.0)
              << " processed_fps=" << (seconds > 0.0 ? processed / seconds : 0.0) << '\n';
}

}  // namespace

int main(int argc, char* argv[]) {
    const char* keys =
        "{help h ? | | Show usage}"
        "{camera | | Hikrobot camera index (default 0)}"
        "{video | | Local video path}"
        "{show | true | Show the preview window}";
    cv::CommandLineParser parser(argc, argv, std::string(keys) + rmvision::runtime::detector_cli_keys);
    parser.about("Aquila RMVision - camera and video detection preview");
    if (parser.has("help")) {
        parser.printMessage();
        return 0;
    }

    try {
        const auto video = parser.get<std::string>("video");
        const bool camera_specified = !parser.get<std::string>("camera").empty();
        const int camera = camera_specified ? parser.get<int>("camera") : 0;
        const bool show = parser.get<bool>("show");
        const auto options = rmvision::runtime::readDetectorOptions(parser);
        if (!parser.check()) {
            parser.printErrors();
            return 1;
        }
        if (camera_specified && !video.empty()) {
            throw std::invalid_argument("Choose either --camera or --video");
        }
        std::signal(SIGINT, requestStop);
        const auto detector = rmvision::components::makeDetector(options);
        const auto source = video.empty() ? rmvision::components::openHikrobotFrameSource(camera)
                                         : rmvision::components::openVideoFrameSource(video);
        preview(*source, *detector, options.backend, show);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Detector preview failed: " << error.what() << '\n';
        return 1;
    }
}
