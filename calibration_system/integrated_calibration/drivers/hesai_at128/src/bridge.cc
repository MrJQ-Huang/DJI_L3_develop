// SDK/ROS dependencies remain in this process, never in the Qt GUI.
#include "hesai_lidar_sdk.hpp"
#include "preview_output.h"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <vector>

namespace {
constexpr size_t kPreviewPointLimit = 12000;
constexpr uint16_t kDefaultDeviceUdpSourcePort = 10000;
using PreviewPoint = std::array<float, 4>;  // x, y, z, intensity

// The decoder's point order follows the firing pattern. Sampling that order
// with a fixed stride keeps only a few scan lines, so use uniform sampling
// after validity filtering instead.
std::vector<PreviewPoint> sample_preview(const std::vector<PreviewPoint>& candidates) {
  if (candidates.size() <= kPreviewPointLimit) return candidates;

  std::vector<PreviewPoint> sampled;
  sampled.reserve(kPreviewPointLimit);
  std::mt19937 generator(0xA128u);
  for (size_t i = 0; i < candidates.size(); ++i) {
    if (i < kPreviewPointLimit) {
      sampled.push_back(candidates[i]);
      continue;
    }
    std::uniform_int_distribution<size_t> distribution(0, i);
    const size_t selected = distribution(generator);
    if (selected < kPreviewPointLimit) sampled[selected] = candidates[i];
  }
  return sampled;
}
}  // namespace

int main(int argc, char** argv) {
  if (argc < 5 || argc > 6) {
    std::cerr << "Usage: at128_bridge device_ip host_ip port correction.dat [device_udp_src_port]\n";
    return 2;
  }
  int port;
  int source_port = kDefaultDeviceUdpSourcePort;
  try { port = std::stoi(argv[3]); } catch (...) { return 2; }
  if (argc == 6) {
    try { source_port = std::stoi(argv[5]); } catch (...) { return 2; }
  }
  in_addr device{}, host{};
  if (port < 1 || port > 65535 || inet_pton(AF_INET, argv[1], &device) != 1 ||
      inet_pton(AF_INET, argv[2], &host) != 1 || !std::ifstream(argv[4]).good() ||
      (source_port != 0 && (source_port < 1024 || source_port > 65535))) {
    std::cerr << "Invalid IPv4 address, UDP port, source port or missing correction file\n";
    return 2;
  }
  // Refuse an already occupied port; do not steal an existing viewer's socket.
  int probe = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in address{}; address.sin_family = AF_INET;
  address.sin_port = htons(port); address.sin_addr = host;
  if (probe < 0 || bind(probe, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
    if (probe >= 0) close(probe);
    std::cerr << "UDP port occupied or host IP unavailable; stop the previous LiDAR reader first\n";
    return 3;
  }
  close(probe);
  // Keep the device arguments out of ROS remapping/parameter parsing.
  char ros_program[] = "at128_bridge";
  char* ros_argv[] = {ros_program, nullptr};
  rclcpp::init(1, ros_argv);
  const char* node_name = std::getenv("HESAI_NODE_NAME");
  auto node = std::make_shared<rclcpp::Node>(
      node_name && *node_name ? node_name : "air_ground_at128");
  const char* frame_id = std::getenv("HESAI_FRAME_ID");
  const std::string output_frame = frame_id && *frame_id ? frame_id : "hesai_lidar";
  const char* topic = std::getenv("AT128_POINTCLOUD_TOPIC");
  auto publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      topic && *topic ? topic : "/hesai/points", rclcpp::SensorDataQoS().keep_last(2));
  DriverParam param;
  param.input_param.source_type = hesai::lidar::DATA_FROM_LIDAR;
  param.input_param.device_ip_address = argv[1];
  param.input_param.host_ip_address = argv[2];
  param.input_param.udp_port = port;
  param.input_param.device_udp_src_port = static_cast<uint16_t>(source_port);
  param.input_param.use_ptc_connected = false;
  param.input_param.recv_point_cloud_timeout = 8;
  param.input_param.correction_file_path = argv[4];
  const char* firetimes = std::getenv("HESAI_FIRETIMES");
  const char* model = std::getenv("HESAI_MODEL");
  const bool is_qt128 = model && std::string(model) == "QT128";
  if (firetimes && *firetimes) {
    if (!std::ifstream(firetimes).good()) {
      std::cerr << "Missing firing time correction file\n";
      return 2;
    }
    param.input_param.firetimes_path = firetimes;
  } else if (is_qt128) {
    std::cerr << "QT128 requires its firing time correction file\n";
    return 2;
  }
  param.decoder_param.socket_buffer_size = 10485760;
  param.decoder_param.thread_num = 1;
  param.use_gpu = false;
  PreviewOutput output(std::getenv("HESAI_PREVIEW_SOCKET"));
  HesaiLidarSdk<LidarPointXYZICRT> sdk;
  sdk.Init(param);
  auto last_preview = std::chrono::steady_clock::now();
  const char* display_mode = std::getenv("AT128_DISPLAY_MODE");
  bool display_all = display_mode && std::string(display_mode) == "all";
  const int stdin_flags = fcntl(STDIN_FILENO, F_GETFL, 0);
  if (stdin_flags >= 0) fcntl(STDIN_FILENO, F_SETFL, stdin_flags | O_NONBLOCK);
  auto rate_start = last_preview;
  unsigned frames = 0;
  double rate = 0;
  sdk.RegRecvCallback([&](const LidarDecodedFrame<LidarPointXYZICRT>& frame) {
    if (!rclcpp::ok()) return;
    // The Qt owner sends A/P over stdin; switching never restarts acquisition.
    char commands[64];
    ssize_t command_count = read(STDIN_FILENO, commands, sizeof(commands));
    for (ssize_t i = 0; i < command_count; ++i) {
      if (commands[i] == 'A') display_all = true;
      if (commands[i] == 'P') display_all = false;
    }
    auto now = std::chrono::steady_clock::now();
    ++frames;
    double elapsed = std::chrono::duration<double>(now - rate_start).count();
    if (elapsed >= 1) { rate = frames / elapsed; frames = 0; rate_start = now; }
    bool preview = now - last_preview >= std::chrono::milliseconds(200);
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = output_frame;
    msg.header.stamp = node->now(); // Arrival time, NOT hardware synchronization.
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(7,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
      "ring", 1, sensor_msgs::msg::PointField::UINT16,
      "confidence", 1, sensor_msgs::msg::PointField::UINT8,
      "timestamp", 1, sensor_msgs::msg::PointField::FLOAT64);
    modifier.resize(frame.points_num);
    sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z"),
        intensity(msg, "intensity");
    sensor_msgs::PointCloud2Iterator<uint16_t> ring(msg, "ring");
    sensor_msgs::PointCloud2Iterator<uint8_t> confidence(msg, "confidence");
    sensor_msgs::PointCloud2Iterator<double> timestamp(msg, "timestamp");
    size_t valid = 0;
    std::vector<PreviewPoint> preview_candidates;
    if (preview) preview_candidates.reserve(std::min<size_t>(frame.points_num, 50000));
    for (uint32_t i = 0; i < frame.points_num; ++i) {
      const auto& p = frame.points[i];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
          (p.x == 0 && p.y == 0 && p.z == 0)) continue;
      // QT128 reserves near-zero ranges for non-ranging status values.
      if (is_qt128 &&
          p.x * p.x + p.y * p.y + p.z * p.z < 0.048f * 0.048f) continue;
      *x = p.x; *y = p.y; *z = p.z; *intensity = p.intensity;
      *ring = p.ring; *confidence = p.confidence; *timestamp = p.timestamp;
      ++x; ++y; ++z; ++intensity; ++ring; ++confidence; ++timestamp; ++valid;
      if (preview) preview_candidates.push_back(
          {p.x, p.y, p.z, static_cast<float>(p.intensity)});
    }
    modifier.resize(valid); msg.is_dense = true;
    publisher->publish(msg);
    if (preview) {
      last_preview = now;
      PreviewOutput::Frame display;
      display.points = display_all ? std::move(preview_candidates) : sample_preview(preview_candidates);
      display.raw = frame.points_num;
      display.valid = valid;
      display.all = display_all;
      display.rate = rate;
      output.Submit(std::move(display));
    }
  });
  sdk.Start();
  if (sdk.lidar_ptr_->GetInitFinish(FailInit)) { sdk.Stop(); return 4; }
  rclcpp::spin(node);
  sdk.Stop(); rclcpp::shutdown();
  return 0;
}
