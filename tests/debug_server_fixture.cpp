#include "web/debug_server.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

// A hardware-free process used by the real browser smoke test.
int main(int argc, char ** argv)
{
  vision::web::Config cfg;
  cfg.host = "127.0.0.1";
  cfg.port = argc > 1 ? static_cast<uint16_t>(std::atoi(argv[1])) : 0;
  cfg.prefer_vpu = false;
  vision::web::DebugServer server(cfg);
  if (!server.start()) { std::cerr << server.lastError() << '\n'; return 1; }
  std::cout << server.port() << std::endl;
  server.setStatus("{\"camera\":{\"online\":true,\"source\":\"synthetic\"},\"planning_only\":true}", "{\"control\":false,\"solve_ms\":0}");
  cv::Mat raw(480 * 3 / 2, 640, CV_8UC1, cv::Scalar(128));
  for (int y = 0; y < 480; ++y) {
    auto * row = raw.ptr<uchar>(y);
    for (int x = 0; x < 640; ++x) row[x] = static_cast<uchar>(20 + x * 200 / 640);
  }
  for (int frame = 0; frame < 900; ++frame) {
    server.publish(raw, {}, frame);
    std::this_thread::sleep_for(std::chrono::milliseconds(67));
  }
}
