#ifndef VISION_WEB_DEBUG_SERVER_HPP
#define VISION_WEB_DEBUG_SERVER_HPP

#include <opencv2/core.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace vision::web
{
struct Config
{
  bool enabled = true;
  std::string host = "0.0.0.0";
  uint16_t port = 8315;
  int fps = 15;
  int max_width = 640;
  int jpeg_quality = 70;
  bool prefer_vpu = true;
  unsigned max_stream_clients = 4;
  int write_timeout_ms = 2000;
};

struct Stats
{
  uint64_t submitted = 0;
  uint64_t replaced = 0;
  uint64_t encoded = 0;
  uint64_t encode_failures = 0;
  uint64_t rejected_clients = 0;
  unsigned stream_clients = 0;
  unsigned connections = 0;
};

/// Read-only HTTP preview. A single producer encodes both views once; clients only copy JPEG refs.
/// Lifecycle methods are called by the owner thread. publish/setStatus/stats are thread-safe.
/// publish accepts packed NV12 (CV_8UC1, h*3/2 rows); it rate-limits before cloning source data.
class DebugServer
{
public:
  explicit DebugServer(Config config = {});
  ~DebugServer();
  DebugServer(const DebugServer &) = delete;
  DebugServer & operator=(const DebugServer &) = delete;

  bool start();
  void stop();
  uint16_t port() const;
  std::string lastError() const;
  bool publish(const cv::Mat & raw_nv12, const cv::Mat & overlay_nv12, uint64_t frame_id);
  void setStatus(std::string status_json, std::string plan_json = "{}");
  Stats stats() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace vision::web

#endif
