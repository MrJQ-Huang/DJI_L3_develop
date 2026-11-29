#include "ptc_client.h"

#include <arpa/inet.h>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv) {
  if (argc != 3 && argc != 4) {
    std::cerr << "Usage: at128_fetch_correction device_ip output.dat [angle|firetime]\n";
    return 2;
  }
  const std::string kind = argc == 4 ? argv[3] : "angle";
  if (kind != "angle" && kind != "firetime") return 2;
  in_addr address{};
  if (inet_pton(AF_INET, argv[1], &address) != 1) {
    std::cerr << "Invalid device IPv4 address\n";
    return 2;
  }

  hesai::lidar::PtcClient client(argv[1], 9347);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!client.IsOpen() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  hesai::lidar::u8Array_t data;
  if (!client.IsOpen() ||
      (kind == "firetime" ? client.GetFiretimesInfo(data) : client.GetCorrectionInfo(data)) != 0 ||
      data.empty()) {
    std::cerr << "Failed to read correction data from " << argv[1] << "\n";
    return 1;
  }

  const std::string output(argv[2]);
  const std::string temporary = output + ".tmp";
  {
    std::ofstream file(temporary, std::ios::binary | std::ios::trunc);
    file.write(reinterpret_cast<const char*>(data.data()), data.size());
    file.close();
    if (!file) {
      std::remove(temporary.c_str());
      std::cerr << "Failed to write " << output << "\n";
      return 1;
    }
  }
  if (std::rename(temporary.c_str(), output.c_str()) != 0) {
    std::remove(temporary.c_str());
    std::cerr << "Failed to install " << output << "\n";
    return 1;
  }
  std::cout << "Saved " << data.size() << " bytes to " << output << "\n";
}
