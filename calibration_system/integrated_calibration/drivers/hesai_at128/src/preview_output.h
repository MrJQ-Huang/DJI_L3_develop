#pragma once

#include <sys/socket.h>
#include <sys/un.h>
#include <poll.h>
#include <unistd.h>
#include <fcntl.h>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// A stalled viewer may lose display frames, but must never block SDK callbacks.
class PreviewOutput {
 public:
  using Point = std::array<float, 4>;
  struct Frame {
    std::vector<Point> points;
    uint32_t raw = 0, valid = 0;
    bool all = false;
    double rate = 0;
  };

  explicit PreviewOutput(const char* path) : path_(path ? path : "") {
    if (path_.empty()) {
      const int flags = fcntl(STDOUT_FILENO, F_GETFL, 0);
      if (flags >= 0) fcntl(STDOUT_FILENO, F_SETFL, flags | O_NONBLOCK);
    }
    worker_ = std::thread([this] { Run(); });
  }
  ~PreviewOutput() {
    stopping_ = true;
    ready_.notify_one();
    worker_.join();
    if (socket_ >= 0) close(socket_);
  }
  void Submit(Frame frame) {
    {
      std::lock_guard<std::mutex> guard(mutex_);
      latest_ = std::move(frame);
      pending_ = true;
    }
    ready_.notify_one();
  }

 private:
  bool Write(int fd, const void* data, size_t size, bool socket) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    const char* bytes = static_cast<const char*>(data);
    while (size && !stopping_) {
      if (std::chrono::steady_clock::now() >= deadline) return false;
      pollfd item{fd, POLLOUT, 0};
      if (poll(&item, 1, 10) <= 0) continue;
      const ssize_t sent = socket ? send(fd, bytes, size, MSG_DONTWAIT | MSG_NOSIGNAL)
                                  : write(fd, bytes, size);
      if (sent > 0) { bytes += sent; size -= sent; }
      else if (sent < 0 && (errno == EAGAIN || errno == EINTR)) continue;
      else return false;
    }
    return size == 0;
  }
  void Send(const Frame& frame) {
    if (path_.empty()) {
      std::ostringstream text;
      text << "\nAT128_JSON {\"rate\":" << frame.rate << ",\"valid\":" << frame.valid
           << ",\"raw\":" << frame.raw << ",\"display_mode\":\""
           << (frame.all ? "all" : "preview") << "\",\"points\":[";
      text << std::fixed << std::setprecision(3);
      for (size_t i = 0; i < frame.points.size(); ++i) {
        const auto& p = frame.points[i];
        if (i) text << ',';
        text << '[' << p[0] << ',' << p[1] << ',' << p[2] << ',' << p[3] << ']';
      }
      text << "]}\n";
      const auto output = text.str();
      Write(STDOUT_FILENO, output.data(), output.size(), false);
      return;
    }
    if (socket_ < 0) {
      sockaddr_un address{};
      address.sun_family = AF_UNIX;
      if (path_.size() >= sizeof(address.sun_path)) return;
      std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1);
      socket_ = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0);
      if (socket_ < 0) return;
      if (connect(socket_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
        close(socket_); socket_ = -1; return;
      }
    }
    // v1: little-endian magic[8], count/raw/valid/mode u32, rate f64, XYZI f32.
    static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "Preview requires little endian");
    std::array<char, 32> header{};
    std::memcpy(header.data(), "AGPCPC01", 8);
    const uint32_t fields[] = {static_cast<uint32_t>(frame.points.size()), frame.raw,
                              frame.valid, frame.all ? 1u : 0u};
    std::memcpy(header.data() + 8, fields, sizeof(fields));
    std::memcpy(header.data() + 24, &frame.rate, sizeof(double));
    if (!Write(socket_, header.data(), header.size(), true) ||
        !Write(socket_, frame.points.data(), frame.points.size() * sizeof(Point), true)) {
      close(socket_); socket_ = -1;
    }
  }
  void Run() {
    while (!stopping_) {
      Frame frame;
      {
        std::unique_lock<std::mutex> guard(mutex_);
        ready_.wait(guard, [this] { return stopping_ || pending_; });
        if (stopping_) break;
        frame = std::move(latest_);
        pending_ = false;
      }
      Send(frame);
    }
  }
  std::string path_;
  int socket_ = -1;
  std::atomic<bool> stopping_{false};
  std::mutex mutex_;
  std::condition_variable ready_;
  bool pending_ = false;
  Frame latest_;
  std::thread worker_;
};
