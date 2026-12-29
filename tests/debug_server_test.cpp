#include "web/debug_server.hpp"

#include <opencv2/imgcodecs.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
using namespace std::chrono_literals;

void require(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

template <typename F> void eventually(F predicate, const char * message)
{
  const auto end = std::chrono::steady_clock::now() + 3s;
  do {
    if (predicate()) return;
    std::this_thread::sleep_for(10ms);
  } while (std::chrono::steady_clock::now() < end);
  throw std::runtime_error(message);
}

struct Client
{
  int fd = -1;
  std::string buffered;
  explicit Client(uint16_t port, const std::string & path, const std::string & method = "GET")
  {
    fd = socket(AF_INET, SOCK_STREAM, 0);
    require(fd >= 0, "client socket");
    timeval timeout{3, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &address.sin_addr);
    require(connect(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0, "connect");
    const auto request = method + " " + path + " HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n";
    require(send(fd, request.data(), request.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(request.size()), "request send");
  }
  ~Client() { if (fd >= 0) { shutdown(fd, SHUT_RDWR); close(fd); } }
  Client(const Client &) = delete;
  Client & operator=(const Client &) = delete;
  std::string through(const std::string & delimiter)
  {
    for (;;) {
      const auto found = buffered.find(delimiter);
      if (found != std::string::npos) {
        const auto result = buffered.substr(0, found + delimiter.size());
        buffered.erase(0, found + delimiter.size());
        return result;
      }
      char bytes[8192];
      const auto n = recv(fd, bytes, sizeof(bytes), 0);
      require(n > 0, "response receive");
      buffered.append(bytes, n);
    }
  }
  std::string all()
  {
    std::string result = std::move(buffered);
    char bytes[8192];
    for (;;) {
      const auto n = recv(fd, bytes, sizeof(bytes), 0);
      if (n == 0) return result;
      require(n > 0, "finite response receive");
      result.append(bytes, n);
    }
  }
  cv::Mat frame(uint64_t expected_id)
  {
    const auto header = through("\r\n\r\n");
    require(header.find("X-Frame-Id: " + std::to_string(expected_id)) != std::string::npos, "stream frame id");
    const auto length_at = header.find("Content-Length: ");
    require(length_at != std::string::npos, "JPEG length header");
    const auto length = std::stoul(header.substr(length_at + 16));
    while (buffered.size() < length) {
      char bytes[8192];
      const auto n = recv(fd, bytes, sizeof(bytes), 0);
      require(n > 0, "JPEG receive");
      buffered.append(bytes, n);
    }
    std::vector<uchar> jpeg(buffered.begin(), buffered.begin() + length);
    buffered.erase(0, length);
    return cv::imdecode(jpeg, cv::IMREAD_COLOR);
  }
};

std::string get(uint16_t port, const std::string & path)
{
  Client client(port, path);
  return client.all();
}
}  // namespace

int main()
{
  try {
    vision::web::Config cfg;
    cfg.host = "127.0.0.1";
    cfg.port = 0;
    cfg.prefer_vpu = false;
    vision::web::DebugServer server(cfg);
    require(server.start(), "server start");
    require(server.port() != 0, "ephemeral port");
    server.setStatus("{\"camera\":\"online\",\"planning_only\":true}", "{\"control\":false}");

    const auto page = get(server.port(), "/");
    require(page.find("200 OK") != std::string::npos && page.find("id=\"preview\"") != std::string::npos, "embedded browser page");
    require(page.find("/status") != std::string::npos && page.find("/plan") != std::string::npos, "read-only state routes on page");
    require(get(server.port(), "/status").find("\"planning_only\":true") != std::string::npos, "status JSON");
    require(get(server.port(), "/plan").find("\"control\":false") != std::string::npos, "plan JSON");
    require(get(server.port(), "/../configs/auto_aim.yaml").find("404 Not Found") != std::string::npos, "no filesystem routes");
    {
      Client post(server.port(), "/status", "POST");
      require(post.all().find("405 Method Not Allowed") != std::string::npos, "POST rejected");
    }
    require(!server.publish({}, {}, 0), "invalid image rejected");
    constexpr int w = 1280, h = 768;
    cv::Mat raw(h * 3 / 2, w, CV_8UC1, cv::Scalar(128));
    cv::Mat overlay = raw.clone();
    for (int y = 0; y < h; ++y) {
      std::fill(raw.ptr<uchar>(y), raw.ptr<uchar>(y) + w, 50);
      std::fill(overlay.ptr<uchar>(y), overlay.ptr<uchar>(y) + w, 190);
    }
    require(server.publish(raw, overlay, 42), "frame accepted");
    raw.setTo(0); overlay.setTo(0);  // A submitted frame must own its bytes.
    require(!server.publish(raw, overlay, 43), "producer rate limit");
    eventually([&] { return server.stats().encoded == 1; }, "encoder worker produces frame");
    {
      Client original(server.port(), "/stream");
      Client annotated(server.port(), "/stream?overlay=1");
      require(original.through("\r\n\r\n").find("200 OK") != std::string::npos, "raw stream");
      require(annotated.through("\r\n\r\n").find("200 OK") != std::string::npos, "overlay stream");
      const auto a = original.frame(42), b = annotated.frame(42);
      require(!a.empty() && a.cols == 640 && a.rows == 384, "serial preview scaling geometry");
      require(cv::mean(a)[0] > 30 && cv::mean(a)[0] < 50, "owned original source content");
      require(cv::mean(b)[0] > 185 && cv::mean(b)[0] < 215, "owned overlay source content");
      Client third(server.port(), "/stream"), fourth(server.port(), "/stream");
      require(third.through("\r\n\r\n").find("200 OK") != std::string::npos, "third stream");
      require(fourth.through("\r\n\r\n").find("200 OK") != std::string::npos, "fourth stream");
      Client fifth(server.port(), "/stream");
      require(fifth.all().find("503 Service Unavailable") != std::string::npos, "fifth stream rejected");
      require(server.stats().encoded == 1, "clients reuse encoded frames");
    }
    eventually([&] { return server.stats().stream_clients == 0; }, "closed stream slots reclaimed without new frames");
    {
      // A reader that stops consuming must not retain a preview slot or stall the producer.
      Client slow(server.port(), "/stream");
      slow.through("\r\n\r\n");
      int receive_buffer = 1024;
      setsockopt(slow.fd, SOL_SOCKET, SO_RCVBUF, &receive_buffer, sizeof(receive_buffer));
      cv::Mat noise(480 * 3 / 2, 640, CV_8UC1);
      cv::randu(noise, 16, 236);
      const auto end = std::chrono::steady_clock::now() + 5s;
      uint64_t id = 100;
      while (server.stats().stream_clients != 0 && std::chrono::steady_clock::now() < end) {
        server.publish(noise, {}, id++);
        require(get(server.port(), "/status").find("200 OK") != std::string::npos, "slow stream does not block state requests");
        std::this_thread::sleep_for(75ms);
      }
      require(server.stats().stream_clients == 0, "slow reader disconnected after bounded writes");
      require(server.stats().encoded > 5, "producer continues encoding while client stalls");
    }
    for (int i = 0; i < 100; ++i) require(get(server.port(), "/status").find("200 OK") != std::string::npos, "repeated short request");
    eventually([&] { return server.stats().connections == 0; }, "short request workers reclaimed");
    {
      Client idle(server.port(), "/stream");
      idle.through("\r\n\r\n");
      const auto before = std::chrono::steady_clock::now();
      server.stop();
      require(std::chrono::steady_clock::now() - before < 1500ms, "stop wakes stream consumers");
    }
    require(server.stats().connections == 0 && server.stats().stream_clients == 0, "all client threads joined");
    require(!server.publish(raw, {}, 44), "stopped server rejects image");
    require(server.start(), "restart supported");
    require(get(server.port(), "/status").find("200 OK") != std::string::npos, "restarted server responds");
    server.stop();
    std::cout << "PASS: DebugServer real HTTP, JPEG ownership/scaling, shared encoding, connection limits and shutdown\n";
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
