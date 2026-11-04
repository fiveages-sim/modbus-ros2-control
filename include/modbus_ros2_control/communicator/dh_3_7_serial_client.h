#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace modbus_ros2_control
{
// Single-owner transport. Throws on malformed frames, timeout or negative ACK;
// never retries writes (especially homing) implicitly.
class DH3_7SerialClient
{
public:
  DH3_7SerialClient() = default;
  DH3_7SerialClient(const DH3_7SerialClient&) = delete;
  DH3_7SerialClient& operator=(const DH3_7SerialClient&) = delete;
  ~DH3_7SerialClient();
  void open(const std::string& port, int baudrate, uint8_t id, int timeout_ms);
  void close();
  std::vector<uint16_t> read(const std::vector<uint16_t>& addresses);
  void write(const std::vector<std::pair<uint16_t, uint16_t>>& values);
  static uint16_t crc16(const uint8_t* bytes, std::size_t count);
  static std::vector<uint8_t> frame(uint8_t id, uint8_t function,
    const std::vector<uint8_t>& data);

private:
  std::vector<uint8_t> exchange(uint8_t function, const std::vector<uint8_t>& data);
  void wait_ready(short events, std::chrono::steady_clock::time_point deadline);
  int fd_{-1};
  bool exclusive_{false};
  uint8_t id_{1};
  int timeout_ms_{50};
};
}  // namespace modbus_ros2_control
