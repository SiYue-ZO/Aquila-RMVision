#pragma once

#include "utils/messages.hpp"

#include <memory>
#include <optional>
#include <string>

namespace rmvision::components {

class FrameSource {
public:
    virtual ~FrameSource() = default;
    // 文件结束返回 nullopt，采集失败通过异常报告。
    virtual std::optional<ImageFrame> next() = 0;
};

class DemoFrameSource final : public FrameSource {
public:
    explicit DemoFrameSource(int frame_count) : frame_count_(frame_count) {}

    std::optional<ImageFrame> next() override;

private:
    int frame_count_{};
    int next_frame_{};
};

std::unique_ptr<FrameSource> openVideoFrameSource(const std::string& path);
std::unique_ptr<FrameSource> openHikrobotFrameSource(int index);

}  // namespace rmvision::components
