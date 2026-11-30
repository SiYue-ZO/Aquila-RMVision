// 参数扫描实验工具：用仓库真实的 TraditionalArmorDetector 跑合成图集，
// 输出每个 (模糊核大小, min_light_aspect_ratio) 组合下的检出结果。
//
// 为什么要单独写一个工具，而不是改 detector_test.cpp？
//   detector_test.cpp 是回归测试，目的是"通过/失败"，不该塞入实验逻辑。
//   实验工具要的是"枚举大量参数组合并输出数值"，两者职责不同，分开写。
//
// 编译方式见 docs/parameter-robustness.md，本文件不修改仓库构建配置。
//
// 本文件由 WorkBuddy Agent 辅助编写，关键逻辑逐行注释以便审查。

#include "components/detector/detector.hpp"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;
using rmvision::ArmorColor;
using rmvision::ImageFrame;
using rmvision::components::TraditionalArmorDetector;
using rmvision::components::TraditionalDetectorParams;

struct Result {
    std::string mode;       // physical（真实运动模糊）或 geometric（只改长宽比）
    int kernel_size;
    float aspect_ratio;
    std::size_t red_count;
    std::size_t blue_count;
    double elapsed_ms;
};

// 从文件名 physical_07.png / geometric_07.png 中解析出模式与核大小。
// 用文件名传参而不是另建 manifest，是为了让图像自带元信息，减少不一致的可能。
std::pair<std::string, int> parseImageName(const fs::path& path) {
    const std::string stem = path.stem().string();
    const auto pos = stem.find('_');
    if (pos == std::string::npos) {
        throw std::runtime_error("Bad image name, expected <mode>_XX.png: " + path.string());
    }
    const std::string mode = stem.substr(0, pos);
    if (mode != "physical" && mode != "geometric") {
        throw std::runtime_error("Unknown mode in image name: " + path.string());
    }
    return {mode, std::stoi(stem.substr(pos + 1))};
}

int parseKernel(const fs::path& path) {
    return parseImageName(path).second;
}

// 收集图像文件并按模糊核大小排序，保证输出 CSV 的行顺序可预测。
std::vector<fs::path> collectImages(const fs::path& directory) {
    std::vector<fs::path> images;
    for (const auto& entry : fs::directory_iterator(directory)) {
        if (entry.is_regular_file() && entry.path().extension() == ".png") {
            images.push_back(entry.path());
        }
    }
    if (images.empty()) {
        throw std::runtime_error("No PNG images found in: " + directory.string());
    }
    std::sort(images.begin(), images.end(), [](const fs::path& a, const fs::path& b) {
        return parseKernel(a) < parseKernel(b);
    });
    return images;
}

// 统计检出结果里红蓝装甲板各自的数量。
// 分开统计是为了验证颜色筛选是否稳定，而不只是总数对不对。
std::pair<std::size_t, std::size_t> countColors(
    const rmvision::DetectionFrame& detections) {
    std::size_t red = 0;
    std::size_t blue = 0;
    for (const auto& armor : detections.detections) {
        if (armor.color == ArmorColor::red) {
            ++red;
        } else if (armor.color == ArmorColor::blue) {
            ++blue;
        }
    }
    return {red, blue};
}

Result runOne(const fs::path& image_path, float aspect_ratio) {
    const cv::Mat image = cv::imread(image_path.string(), cv::IMREAD_COLOR);
    if (image.empty()) {
        throw std::runtime_error("Cannot load image: " + image_path.string());
    }
    const auto [mode, kernel] = parseImageName(image_path);

    // 每次实验都从默认参数出发，只改这一项。
    // 这是控制变量法：保证检出差异只能来自 min_light_aspect_ratio。
    TraditionalDetectorParams params;
    params.min_light_aspect_ratio = aspect_ratio;
    TraditionalArmorDetector detector(params);

    ImageFrame frame;
    frame.sequence = static_cast<std::uint64_t>(kernel);
    frame.image = image;
    frame.capture_time = std::chrono::steady_clock::now();

    // 计时只包围 detect 调用，与仓库 detector_video_test.cpp 的口径一致。
    const auto start = std::chrono::steady_clock::now();
    const auto detections = detector.detect(frame);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();

    const auto [red, blue] = countColors(detections);
    return {mode, kernel, aspect_ratio, red, blue, elapsed_ms};
}

void writeCsv(const fs::path& output, const std::vector<Result>& results) {
    std::ofstream csv(output);
    if (!csv) {
        throw std::runtime_error("Cannot create CSV: " + output.string());
    }
    csv << "mode,kernel_size,min_aspect_ratio,red_count,blue_count,total,elapsed_ms\n";
    csv << std::fixed << std::setprecision(4);
    for (const auto& result : results) {
        csv << result.mode << ',' << result.kernel_size << ',' << result.aspect_ratio << ','
            << result.red_count << ',' << result.blue_count << ','
            << (result.red_count + result.blue_count) << ','
            << result.elapsed_ms << '\n';
    }
}

int run(const fs::path& image_dir, const fs::path& output_csv,
        const std::vector<float>& ratios) {
    const auto images = collectImages(image_dir);
    std::vector<Result> results;

    // 双重循环：外层遍历图像（模糊强度），内层遍历参数。
    // 每个组合都是一次独立的 detect 调用，互不污染。
    for (const auto& image : images) {
        for (const float ratio : ratios) {
            const auto result = runOne(image, ratio);
            results.push_back(result);
            std::cout << result.mode << " kernel=" << std::setw(2) << result.kernel_size
                      << " ratio=" << std::fixed << std::setprecision(2) << ratio
                      << " red=" << result.red_count
                      << " blue=" << result.blue_count << '\n';
        }
    }

    writeCsv(output_csv, results);
    std::cout << "\n完成 " << results.size() << " 组实验，结果写入 " << output_csv << '\n';
    return 0;
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc != 3) {
        std::cerr << "Usage: param_sweep <image-dir> <output.csv>\n";
        return 1;
    }

    // 待测阈值：1.2 到 2.6，包含默认值 2.0。
    // 低于 1.2 会让大量噪点通过筛选，高于 2.6 则在清晰图上都可能漏检。
    const std::vector<float> ratios{1.2F, 1.4F, 1.6F, 1.8F, 2.0F, 2.2F, 2.4F, 2.6F};

    try {
        return run(fs::path(argv[1]), fs::path(argv[2]), ratios);
    } catch (const std::exception& error) {
        std::cerr << "param_sweep failed: " << error.what() << '\n';
        return 1;
    }
}
