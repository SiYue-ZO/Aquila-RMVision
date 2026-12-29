#include "web/debug_server.hpp"

#include "tools/web_encoder.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>
#include <utility>
#include <vector>

namespace vision::web
{
namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr const char * kPage = R"HTML(<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Aquila-RMVision 自瞄调试</title><style>
:root{font-family:system-ui,sans-serif;color:#e5eaf2;background:#121722;color-scheme:dark}body{max-width:1250px;margin:24px auto;padding:0 16px}header{display:flex;justify-content:space-between;align-items:center;gap:16px}h1{font-size:24px}p{color:#aeb9cb;line-height:1.6}.tag{border:1px solid #697b99;border-radius:6px;padding:5px 10px;font-size:13px}main{display:grid;grid-template-columns:minmax(0,2fr) minmax(280px,1fr);gap:18px}.panel{background:#1b2433;border:1px solid #33425b;border-radius:10px;padding:16px}img{display:block;width:100%;min-height:100px;object-fit:contain;background:#0c111b;border-radius:6px}nav{display:flex;gap:10px;margin-bottom:12px}button{border:1px solid #587099;border-radius:6px;background:#253650;color:inherit;padding:8px 16px;cursor:pointer}button[aria-pressed=true]{background:#3561a3}pre{white-space:pre-wrap;overflow-wrap:anywhere;font-size:12px;line-height:1.55;max-height:480px;overflow:auto}.error{color:#ffbc7b}h2{font-size:16px;margin-top:0}@media(max-width:850px){main{grid-template-columns:1fr}header{align-items:flex-start;flex-direction:column}}
</style></head><body><header><h1>Aquila 装甲板自瞄</h1><span class="tag">只读调试 · 控制状态以右侧数据为准</span></header>
<p>海康相机 / BPU 推理。原图与叠加图共享采集帧；未标定或姿态不可用时不显示有效三维规划。</p>
<main><section class="panel"><nav><button id="raw" aria-pressed="false">原图</button><button id="overlay" aria-pressed="true">检测与预测叠加</button><button id="reconnect">重连画面</button></nav><img id="preview" alt="等待相机图像"><p id="streamState">等待新帧；相机断开时可继续查看状态。</p></section>
<aside><section class="panel"><h2>设备与链路</h2><div id="health">正在读取状态…</div><pre id="status"></pre></section><section class="panel" style="margin-top:18px"><h2>规划与时延</h2><pre id="plan">等待状态…</pre></section></aside></main>
<script>
let overlay=true;const image=document.getElementById('preview');
function connect(){image.src='/stream?overlay='+(overlay?'1':'0')+'&t='+Date.now();document.getElementById('streamState').textContent='正在连接预览…'}
for(const name of ['raw','overlay'])document.getElementById(name).onclick=()=>{overlay=name==='overlay';for(const n of ['raw','overlay'])document.getElementById(n).setAttribute('aria-pressed',String((n==='overlay')===overlay));connect()};
document.getElementById('reconnect').onclick=connect;
image.onload=()=>document.getElementById('streamState').textContent=overlay?'叠加预览已连接':'原图预览已连接';
image.onerror=()=>document.getElementById('streamState').textContent='画面暂不可用；检查设备状态后点击重连。';
async function poll(){try{const results=await Promise.all(['/status','/plan'].map(async path=>{const r=await fetch(path,{cache:'no-store'});if(!r.ok)throw Error('HTTP '+r.status);return r.json()}));document.getElementById('status').textContent=JSON.stringify(results[0],null,2);document.getElementById('plan').textContent=JSON.stringify(results[1],null,2);const h=document.getElementById('health');h.textContent='状态连接正常';h.className=''}catch(e){const h=document.getElementById('health');h.textContent='状态读取失败：'+e.message;h.className='error'}finally{setTimeout(poll,1000)}}
connect();poll();
</script></body></html>)HTML";

bool validNv12(const cv::Mat & image)
{
  if (image.empty() || image.type() != CV_8UC1 || image.cols < 4 || image.cols % 2) return false;
  const int h = image.rows * 2 / 3;
  return h >= 4 && !(h % 2) && image.rows == h * 3 / 2;
}

// Explicit serial plane sampling: this worker must not enter the shared OpenCV/TBB thread pool.
cv::Mat previewSize(const cv::Mat & source, int max_width)
{
  const int sw = source.cols, sh = source.rows * 2 / 3;
  const int dw = std::min(sw, max_width) & ~1;
  const int dh = std::max(4, static_cast<int>(static_cast<int64_t>(sh) * dw / sw) & ~1);
  cv::Mat destination(dh * 3 / 2, dw, CV_8UC1);
  for (int y = 0; y < dh; ++y) {
    const uchar * src = source.ptr<uchar>(static_cast<int64_t>(y) * sh / dh);
    uchar * dst = destination.ptr<uchar>(y);
    for (int x = 0; x < dw; ++x) dst[x] = src[static_cast<int64_t>(x) * sw / dw];
  }
  for (int y = 0; y < dh / 2; ++y) {
    const uchar * src = source.ptr<uchar>(sh + static_cast<int64_t>(y) * (sh / 2) / (dh / 2));
    uchar * dst = destination.ptr<uchar>(dh + y);
    for (int x = 0; x < dw / 2; ++x) {
      const int sx = static_cast<int64_t>(x) * (sw / 2) / (dw / 2);
      dst[2 * x] = src[2 * sx];
      dst[2 * x + 1] = src[2 * sx + 1];
    }
  }
  return destination;
}

bool waitSocket(int fd, short events, Clock::time_point deadline)
{
  while (Clock::now() < deadline) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
    pollfd item{fd, events, 0};
    const int result = ::poll(&item, 1, std::max(1, static_cast<int>(remaining.count())));
    if (result > 0) return (item.revents & events) && !(item.revents & (POLLERR | POLLNVAL));
    if (result == 0 || errno != EINTR) return false;
  }
  return false;
}

bool sendBytes(int fd, const void * bytes, size_t size, Clock::time_point deadline)
{
  auto * data = static_cast<const char *>(bytes);
  size_t offset = 0;
  while (offset < size && Clock::now() < deadline) {
    const auto count = ::send(fd, data + offset, size - offset, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (count > 0) offset += static_cast<size_t>(count);
    else if (count < 0 && errno == EINTR) continue;
    else if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      if (!waitSocket(fd, POLLOUT, deadline)) return false;
    } else return false;
  }
  return offset == size;
}

bool sendText(int fd, const std::string & value, Clock::time_point deadline)
{
  return sendBytes(fd, value.data(), value.size(), deadline);
}

std::string readRequest(int fd, int timeout_ms)
{
  std::string request;
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
  while (request.size() < 8192 && Clock::now() < deadline) {
    if (!waitSocket(fd, POLLIN, deadline)) return {};
    char buffer[2048];
    const auto count = ::recv(fd, buffer, sizeof(buffer), MSG_DONTWAIT);
    if (count > 0) {
      request.append(buffer, static_cast<size_t>(count));
      if (request.find("\r\n\r\n") != std::string::npos) return request;
    } else if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) continue;
    else return {};
  }
  return {};
}
}  // namespace

class DebugServer::Impl
{
public:
  explicit Impl(Config config) : cfg(std::move(config))
  {
    cfg.fps = std::clamp(cfg.fps, 1, 60);
    cfg.max_width = std::clamp(cfg.max_width, 4, 640) & ~1;
    cfg.jpeg_quality = std::clamp(cfg.jpeg_quality, 1, 100);
    cfg.max_stream_clients = std::clamp(cfg.max_stream_clients, 1U, 4U);
    cfg.write_timeout_ms = std::clamp(cfg.write_timeout_ms, 100, 2000);
  }

  bool start()
  {
    if (!cfg.enabled || running.load()) return true;
    error.clear();
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) { error = std::strerror(errno); return false; }
    int one = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(cfg.port);
    if (::inet_pton(AF_INET, cfg.host.c_str(), &address.sin_addr) != 1) {
      error = "Web host must be a numeric IPv4 address";
      ::close(fd);
      return false;
    }
    if (::bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0 || ::listen(fd, 16) < 0) {
      error = std::strerror(errno);
      ::close(fd);
      return false;
    }
    socklen_t length = sizeof(address);
    if (::getsockname(fd, reinterpret_cast<sockaddr *>(&address), &length) < 0) {
      error = std::strerror(errno); ::close(fd); return false;
    }
    bound_port.store(ntohs(address.sin_port));
    listen_fd.store(fd);
    {
      std::lock_guard<std::mutex> lock(frame_mutex);
      pending = {};
      latest.reset();
      last_submit = {};
    }
    running.store(true);
    encoder_thread = std::thread([this] { encodeLoop(); });
    accept_thread = std::thread([this] { acceptLoop(); });
    return true;
  }

  void stop()
  {
    if (!running.exchange(false)) return;
    const int fd = listen_fd.exchange(-1);
    // Keep the descriptor allocated until acceptLoop has left poll/accept; closing earlier lets
    // another thread reuse the number while acceptLoop still holds its local descriptor copy.
    if (fd >= 0) ::shutdown(fd, SHUT_RDWR);
    {
      std::lock_guard<std::mutex> lock(client_mutex);
      for (int client : client_fds) ::shutdown(client, SHUT_RDWR);
    }
    frame_changed.notify_all();
    if (accept_thread.joinable()) accept_thread.join();
    if (fd >= 0) ::close(fd);
    if (encoder_thread.joinable()) encoder_thread.join();
    for (auto & worker : workers) if (worker.thread.joinable()) worker.thread.join();
    workers.clear();
  }

  bool publish(const cv::Mat & raw, const cv::Mat & overlay, uint64_t frame_id)
  {
    if (!running.load() || !validNv12(raw) || (!overlay.empty() && (!validNv12(overlay) || overlay.size() != raw.size())))
      return false;
    std::lock_guard<std::mutex> lock(frame_mutex);
    const auto now = Clock::now();
    if (now - last_submit < std::chrono::microseconds(1000000 / cfg.fps)) return false;
    try {
      Frame next;
      next.raw = raw.clone();
      if (!overlay.empty()) next.overlay = overlay.clone();
      next.id = frame_id;
      next.valid = true;
      if (pending.valid) replaced.fetch_add(1);
      pending = std::move(next);
      last_submit = now;
      submitted.fetch_add(1);
    } catch (const cv::Exception &) { return false; }
    frame_changed.notify_all();
    return true;
  }

  void setStatus(std::string state, std::string plan)
  {
    std::lock_guard<std::mutex> lock(status_mutex);
    status_json = std::move(state);
    plan_json = std::move(plan);
  }

  Stats stats() const
  {
    Stats result;
    result.submitted = submitted.load(); result.replaced = replaced.load(); result.encoded = encoded.load();
    result.encode_failures = encode_failures.load(); result.rejected_clients = rejected_clients.load();
    result.stream_clients = stream_clients.load(); result.connections = connections.load();
    return result;
  }

  Config cfg;
  std::atomic<uint16_t> bound_port{0};
  std::string error;

private:
  struct Frame { cv::Mat raw, overlay; uint64_t id = 0; bool valid = false; };
  struct Jpeg { uint64_t id = 0, sequence = 0; std::vector<uchar> raw, overlay; };
  struct Worker { std::thread thread; std::shared_ptr<std::atomic<bool>> done; };

  void encodeLoop()
  {
    std::unique_ptr<tools::WebJpegEncoder> encoder;
    int width = 0, height = 0;
    uint64_t sequence = 0;
    bool use_vpu = cfg.prefer_vpu;
    auto next_encode = Clock::now();
    while (running.load()) {
      Frame frame;
      {
        std::unique_lock<std::mutex> lock(frame_mutex);
        frame_changed.wait(lock, [this] { return !running.load() || pending.valid; });
        if (!running.load()) break;
        frame_changed.wait_until(lock, next_encode, [this] { return !running.load(); });
        if (!running.load()) break;
        frame = std::move(pending);
        pending = {};
      }
      next_encode = Clock::now() + std::chrono::microseconds(1000000 / cfg.fps);
      try {
        auto raw = previewSize(frame.raw, cfg.max_width);
        cv::Mat overlay;
        if (!frame.overlay.empty()) overlay = previewSize(frame.overlay, cfg.max_width);
        const int h = raw.rows * 2 / 3;
        if (!encoder || width != raw.cols || height != h) {
          width = raw.cols; height = h;
          encoder = tools::createWebJpegEncoder(use_vpu, cfg.jpeg_quality, 16000, width, height, 0);
        }
        auto jpeg = std::make_shared<Jpeg>();
        jpeg->id = frame.id;
        bool ok = encoder->encode(raw, jpeg->raw);
        if (ok && !overlay.empty()) ok = encoder->encode(overlay, jpeg->overlay);
        if (!ok) {
          // A failed VPU instance is retired once; a single CPU encoder serves all clients.
          use_vpu = false;
          encoder = std::make_unique<tools::CpuJpegEncoder>(cfg.jpeg_quality, width, height);
          ok = encoder->encode(raw, jpeg->raw);
          if (ok && !overlay.empty()) ok = encoder->encode(overlay, jpeg->overlay);
        }
        if (!ok) { encode_failures.fetch_add(1); continue; }
        if (overlay.empty()) jpeg->overlay = jpeg->raw;
        jpeg->sequence = ++sequence;
        {
          std::lock_guard<std::mutex> lock(frame_mutex);
          latest = std::move(jpeg);
        }
        encoded.fetch_add(1);
        frame_changed.notify_all();
      } catch (const std::exception &) { encode_failures.fetch_add(1); }
    }
  }

  void reap()
  {
    for (auto it = workers.begin(); it != workers.end();) {
      if (it->done->load()) { if (it->thread.joinable()) it->thread.join(); it = workers.erase(it); }
      else ++it;
    }
  }

  void acceptLoop()
  {
    while (running.load()) {
      reap();
      const int listening = listen_fd.load();
      if (listening < 0) break;
      pollfd item{listening, POLLIN, 0};
      const int result = ::poll(&item, 1, 100);
      if (result <= 0 || !(item.revents & POLLIN)) continue;
      const int fd = ::accept(listening, nullptr, nullptr);
      if (fd < 0) continue;
      if (!running.load()) { ::close(fd); break; }
      // Bound short HTTP requests as well as streams, including clients that never send headers.
      if (workers.size() >= 16) {
        rejected_clients.fetch_add(1);
        ::close(fd);
        continue;
      }
      int send_buffer = 64 * 1024;
      ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer));
      {
        std::lock_guard<std::mutex> lock(client_mutex);
        if (!running.load()) { ::close(fd); break; }
        client_fds.insert(fd);
      }
      connections.fetch_add(1);
      auto done = std::make_shared<std::atomic<bool>>(false);
      workers.push_back({std::thread([this, fd, done] {
        try { serve(fd); } catch (const std::exception &) {}
        {
          std::lock_guard<std::mutex> lock(client_mutex);
          client_fds.erase(fd);
          ::shutdown(fd, SHUT_RDWR);
          ::close(fd);
        }
        connections.fetch_sub(1);
        done->store(true);
      }), done});
    }
    reap();
  }

  void response(int fd, const std::string & code, const std::string & type, const std::string & body)
  {
    const auto deadline = Clock::now() + std::chrono::milliseconds(cfg.write_timeout_ms);
    const std::string header = "HTTP/1.1 " + code + "\r\nContent-Type: " + type +
      "\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\nContent-Length: " +
      std::to_string(body.size()) + "\r\n\r\n";
    if (sendText(fd, header, deadline)) sendText(fd, body, deadline);
  }

  void serve(int fd)
  {
    const auto request = readRequest(fd, cfg.write_timeout_ms);
    if (request.empty()) return;
    std::istringstream first_line(request.substr(0, request.find("\r\n")));
    std::string method, target, version;
    first_line >> method >> target >> version;
    if (method != "GET") { response(fd, "405 Method Not Allowed", "application/json", "{\"error\":\"read-only server\"}"); return; }
    const auto separator = target.find('?');
    const auto path = target.substr(0, separator);
    if (path == "/") { response(fd, "200 OK", "text/html; charset=utf-8", kPage); return; }
    if (path == "/status" || path == "/plan") {
      std::string body;
      { std::lock_guard<std::mutex> lock(status_mutex); body = path == "/status" ? status_json : plan_json; }
      response(fd, "200 OK", "application/json; charset=utf-8", body);
      return;
    }
    if (path != "/stream") { response(fd, "404 Not Found", "application/json", "{\"error\":\"not found\"}"); return; }
    unsigned count = stream_clients.load();
    do {
      if (count >= cfg.max_stream_clients) {
        rejected_clients.fetch_add(1);
        response(fd, "503 Service Unavailable", "application/json", "{\"error\":\"preview connection limit\"}");
        return;
      }
    } while (!stream_clients.compare_exchange_weak(count, count + 1));
    struct Release { std::atomic<unsigned> & value; ~Release() { value.fetch_sub(1); } } release{stream_clients};
    bool overlay = false;
    if (separator != std::string::npos) {
      std::istringstream query(target.substr(separator + 1));
      std::string value;
      while (std::getline(query, value, '&')) if (value == "overlay=1") overlay = true;
    }
    if (!sendText(fd, "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
                  Clock::now() + std::chrono::milliseconds(cfg.write_timeout_ms))) return;
    uint64_t sequence = 0;
    while (running.load()) {
      std::shared_ptr<const Jpeg> jpeg;
      {
        std::unique_lock<std::mutex> lock(frame_mutex);
        frame_changed.wait_for(lock, 250ms, [this, sequence] { return !running.load() || (latest && latest->sequence != sequence); });
        if (!running.load()) break;
        if (!latest || latest->sequence == sequence) {
          lock.unlock();
          char c;
          const auto n = ::recv(fd, &c, 1, MSG_PEEK | MSG_DONTWAIT);
          if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) break;
          continue;
        }
        jpeg = latest;
      }
      sequence = jpeg->sequence;
      const auto & bytes = overlay ? jpeg->overlay : jpeg->raw;
      const auto deadline = Clock::now() + std::chrono::milliseconds(cfg.write_timeout_ms);
      const auto header = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + std::to_string(bytes.size()) +
        "\r\nX-Frame-Id: " + std::to_string(jpeg->id) + "\r\n\r\n";
      if (!sendText(fd, header, deadline) || !sendBytes(fd, bytes.data(), bytes.size(), deadline) || !sendText(fd, "\r\n", deadline)) break;
    }
  }

  std::atomic<bool> running{false};
  std::atomic<int> listen_fd{-1};
  std::thread accept_thread, encoder_thread;
  std::vector<Worker> workers;
  std::mutex client_mutex;
  std::set<int> client_fds;
  std::mutex frame_mutex;
  std::condition_variable frame_changed;
  Frame pending;
  std::shared_ptr<const Jpeg> latest;
  Clock::time_point last_submit{};
  std::mutex status_mutex;
  std::string status_json = "{\"state\":\"starting\"}", plan_json = "{}";
  std::atomic<uint64_t> submitted{0}, replaced{0}, encoded{0}, encode_failures{0}, rejected_clients{0};
  std::atomic<unsigned> stream_clients{0}, connections{0};
};

DebugServer::DebugServer(Config config) : impl_(std::make_unique<Impl>(std::move(config))) {}
DebugServer::~DebugServer() { stop(); }
bool DebugServer::start() { return impl_->start(); }
void DebugServer::stop() { impl_->stop(); }
uint16_t DebugServer::port() const { return impl_->bound_port.load(); }
std::string DebugServer::lastError() const { return impl_->error; }
bool DebugServer::publish(const cv::Mat & raw, const cv::Mat & overlay, uint64_t frame_id) { return impl_->publish(raw, overlay, frame_id); }
void DebugServer::setStatus(std::string status_json, std::string plan_json) { impl_->setStatus(std::move(status_json), std::move(plan_json)); }
Stats DebugServer::stats() const { return impl_->stats(); }
}  // namespace vision::web
