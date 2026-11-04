#include "modbus_ros2_control/communicator/dh_3_7_serial_client.h"

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <algorithm>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace modbus_ros2_control
{
namespace
{
void append(std::vector<uint8_t>& data, uint16_t value)
{
  data.push_back(static_cast<uint8_t>(value >> 8));
  data.push_back(static_cast<uint8_t>(value));
}
uint16_t u16(const std::vector<uint8_t>& data, std::size_t offset)
{
  return static_cast<uint16_t>((data.at(offset) << 8) | data.at(offset + 1));
}
}

DH3_7SerialClient::~DH3_7SerialClient() { close(); }

void DH3_7SerialClient::open(const std::string& port, int baudrate, uint8_t id, int timeout_ms)
{
  close();
  if (id == 0 || id == 255 || timeout_ms <= 0) {
    throw std::invalid_argument("DH-3-7: invalid slave ID or timeout");
  }
  speed_t baud;
  switch (baudrate) {
    case 115200: baud = B115200; break;
    case 921600: baud = B921600; break;
    default: throw std::invalid_argument("DH-3-7 supports 115200 or 921600 baud");
  }
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) { throw std::runtime_error("Open " + port + ": " + std::strerror(errno)); }
  try {
    if (flock(fd_, LOCK_EX | LOCK_NB) < 0 || ioctl(fd_, TIOCEXCL) < 0) {
      throw std::runtime_error("DH-3-7 serial port is busy");
    }
    exclusive_ = true;
    termios settings{};
    if (tcgetattr(fd_, &settings) < 0) { throw std::runtime_error("tcgetattr failed"); }
    cfmakeraw(&settings);
    settings.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
    settings.c_cflag |= CS8 | CLOCAL | CREAD;
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    cfsetispeed(&settings, baud);
    cfsetospeed(&settings, baud);
    if (tcsetattr(fd_, TCSANOW, &settings) < 0) {
      throw std::runtime_error("DH-3-7 serial configuration failed");
    }
    tcflush(fd_, TCIOFLUSH);
    id_ = id;
    timeout_ms_ = timeout_ms;
  } catch (...) { close(); throw; }
}

void DH3_7SerialClient::close()
{
  if (fd_ >= 0) {
    if (exclusive_) { ioctl(fd_, TIOCNXCL); }
    ::close(fd_);
    fd_ = -1;
    exclusive_ = false;
  }
}

uint16_t DH3_7SerialClient::crc16(const uint8_t* bytes, std::size_t count)
{
  uint16_t crc = 0xffff;
  for (std::size_t i = 0; i < count; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = static_cast<uint16_t>((crc >> 1) ^ ((crc & 1) ? 0xa001 : 0));
    }
  }
  return crc;
}

std::vector<uint8_t> DH3_7SerialClient::frame(
  uint8_t id, uint8_t function, const std::vector<uint8_t>& data)
{
  if (data.size() > 504) { throw std::invalid_argument("DH-3-7 frame too large"); }
  std::vector<uint8_t> packet{id};
  append(packet, static_cast<uint16_t>(data.size() + 8));
  packet.push_back(function);
  append(packet, static_cast<uint16_t>(data.size() + 2));
  packet.insert(packet.end(), data.begin(), data.end());
  const auto crc = crc16(packet.data(), packet.size());
  packet.push_back(static_cast<uint8_t>(crc));
  packet.push_back(static_cast<uint8_t>(crc >> 8));
  return packet;
}

void DH3_7SerialClient::wait_ready(short events, std::chrono::steady_clock::time_point deadline)
{
  while (true) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now()).count();
    if (remaining <= 0) { throw std::runtime_error("DH-3-7 transaction timeout"); }
    pollfd descriptor{fd_, events, 0};
    const int result = poll(&descriptor, 1, static_cast<int>(remaining));
    if (result < 0 && errno == EINTR) { continue; }
    if (result < 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      throw std::runtime_error("DH-3-7 serial disconnected");
    }
    if (result > 0 && (descriptor.revents & events)) { return; }
  }
}

std::vector<uint8_t> DH3_7SerialClient::exchange(
  uint8_t function, const std::vector<uint8_t>& data)
{
  if (fd_ < 0) { throw std::runtime_error("DH-3-7 serial port not open"); }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms_);
  const auto request = frame(id_, function, data);
  // A failed prior transaction can leave a partial response. Never accept it as
  // feedback for a later request: one request/response is outstanding at a time.
  tcflush(fd_, TCIFLUSH);
  std::size_t sent = 0;
  while (sent < request.size()) {
    wait_ready(POLLOUT, deadline);
    const auto n = ::write(fd_, request.data() + sent, request.size() - sent);
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) { continue; }
    if (n <= 0) { throw std::runtime_error("DH-3-7 serial write failed"); }
    sent += static_cast<std::size_t>(n);
  }
  std::vector<uint8_t> response;
  std::size_t expected = 3;
  while (response.size() < expected) {
    wait_ready(POLLIN, deadline);
    uint8_t bytes[512];
    const auto n = ::read(fd_, bytes, std::min(sizeof(bytes), expected - response.size()));
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) { continue; }
    if (n <= 0) { throw std::runtime_error("DH-3-7 serial read failed"); }
    response.insert(response.end(), bytes, bytes + n);
    if (response.size() >= 3) {
      expected = u16(response, 1);
      if (expected < 9 || expected > 512) { throw std::runtime_error("Invalid DH-3-7 frame length"); }
    }
  }
  const auto size = response.size();
  const auto wire_crc = static_cast<uint16_t>(response[size - 2] | (response[size - 1] << 8));
  if (crc16(response.data(), size - 2) != wire_crc || response[0] != id_ ||
      response[3] != function) {
    throw std::runtime_error("DH-3-7 CRC, slave ID or function mismatch");
  }
  // Firmware replies omit the length field itself; some versions include it.
  if (u16(response, 4) != size - 8 && u16(response, 4) != size - 6) {
    throw std::runtime_error("DH-3-7 payload length mismatch");
  }
  return {response.begin() + 6, response.end() - 2};
}

std::vector<uint16_t> DH3_7SerialClient::read(const std::vector<uint16_t>& addresses)
{
  if (addresses.empty() || addresses.size() > 120) {
    throw std::invalid_argument("Invalid DH-3-7 read count");
  }
  std::vector<uint8_t> data{static_cast<uint8_t>(addresses.size())};
  for (auto addr : addresses) { append(data, addr); }
  const auto response = exchange(0x69, data);
  if (response.size() != 1 + addresses.size() * 2 || response[0] != addresses.size()) {
    throw std::runtime_error("DH-3-7 read parameter count mismatch");
  }
  std::vector<uint16_t> values;
  for (std::size_t i = 0; i < addresses.size(); ++i) { values.push_back(u16(response, 1 + 2 * i)); }
  return values;
}

void DH3_7SerialClient::write(const std::vector<std::pair<uint16_t, uint16_t>>& values)
{
  if (values.empty() || values.size() > 120) { throw std::invalid_argument("Invalid DH-3-7 write count"); }
  std::vector<uint8_t> data{static_cast<uint8_t>(values.size())};
  for (const auto& value : values) { append(data, value.first); append(data, value.second); }
  const auto response = exchange(0x6a, data);
  if (response.size() != 1 || response[0] != 0xff) {
    throw std::runtime_error("DH-3-7 negative or malformed write ACK");
  }
}
}  // namespace modbus_ros2_control
