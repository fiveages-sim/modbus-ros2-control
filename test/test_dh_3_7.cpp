#include <gtest/gtest.h>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <chrono>
#include <map>
#include <mutex>
#include <thread>
#include <functional>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include "modbus_ros2_control/communicator/dh_3_7_serial_client.h"
#include "modbus_ros2_control/hands/dh/dh_3_7_rs485_hardware.h"

using modbus_ros2_control::DH3_7SerialClient;
using modbus_ros2_control::DH3_7RS485Hardware;
using namespace std::chrono_literals;
namespace
{
uint16_t word(const std::vector<uint8_t>& data, std::size_t at)
{ return static_cast<uint16_t>((data.at(at) << 8) | data.at(at + 1)); }
void append(std::vector<uint8_t>& data, uint16_t value)
{ data.push_back(value >> 8); data.push_back(value & 255); }

class Device
{
public:
  Device()
  {
    char name[128];
    if (openpty(&master_, &slave_, name, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty failed");
    }
    path = name;
    values_[0x0201] = values_[0x0205] = 0x1555;
    for (int i = 0; i < 7; ++i) {
      values_[0x0207 + 7 * i] = 1;
      values_[0x0305 + i] = 5000;
      values_[0x010d + 5 * i] = 10;
      values_[0x010e + 5 * i] = 100;
    }
    thread_ = std::thread([this] { serve(); });
  }
  ~Device()
  {
    running_ = false;
    thread_.join();
    ::close(master_); ::close(slave_);
  }
  void set(uint16_t address, uint16_t value)
  { std::lock_guard<std::mutex> lock(mutex_); values_[address] = value; }
  uint16_t get(uint16_t address)
  { std::lock_guard<std::mutex> lock(mutex_); return values_[address]; }
  int writes(uint16_t address)
  { std::lock_guard<std::mutex> lock(mutex_); return writes_[address]; }
  std::string path;
  std::atomic_bool corrupt{false}, negative_ack{false}, silent{false}, wrong_count{false};
  std::atomic_bool wrong_id{false}, inclusive_length{false};
  std::atomic_int position_writes{0}, home_writes{0}, position_reads{0};
  std::atomic_bool never_home{false};
  void begin_busy(int polls)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    values_[0x0201] = 0x2aaa; busy_polls = polls;
  }


private:
  void serve()
  {
    std::vector<uint8_t> buffer;
    while (running_) {
      pollfd p{master_, POLLIN, 0};
      if (poll(&p, 1, 10) <= 0) { continue; }
      uint8_t chunk[512]; const auto n = ::read(master_, chunk, sizeof(chunk));
      if (n <= 0) { continue; }
      buffer.insert(buffer.end(), chunk, chunk + n);
      while (buffer.size() >= 3) {
        const auto size = word(buffer, 1);
        if (buffer.size() < size) { break; }
        std::vector<uint8_t> request(buffer.begin(), buffer.begin() + size);
        buffer.erase(buffer.begin(), buffer.begin() + size);
        handle(request);
      }
    }
  }
  void handle(const std::vector<uint8_t>& request)
  {
    if (silent) { return; }
    std::vector<uint8_t> data;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const unsigned count = request.at(6);
      if (request.at(3) == 0x69) {
        data.push_back(wrong_count ? count - 1 : count);
        for (unsigned i = 0; i < count; ++i) {
          const auto address = word(request, 7 + i * 2);
          if (address == 0x0201 && busy_polls > 0 && --busy_polls == 0) {
            values_[0x0201] = 0x1555;
          }
          if (address == 0x0208) { ++position_reads; }
          append(data, values_[address]);
        }
      } else {
        data.push_back(negative_ack ? 0xcc : 0xff);
        if (!negative_ack) {
          for (unsigned i = 0; i < count; ++i) {
            const auto address = word(request, 7 + i * 4);
            const auto value = word(request, 9 + i * 4);
            values_[address] = value; ++writes_[address];
            if (address == 0x0100) {
              ++home_writes;
              if (!never_home) { values_[0x0201] = 0x1555; }
            }
            for (int axis = 0; axis < 7; ++axis) {
              if (address == 0x010c + 5 * axis) {
                values_[0x0208 + 7 * axis] = value;
                if (axis == 0) { ++position_writes; }
              }
            }
          }
        }
      }
    }
    auto response = DH3_7SerialClient::frame(wrong_id ? 2 : 1, request[3], data);
    if (!inclusive_length) {
      const auto size = data.size(); response[4] = size >> 8; response[5] = size & 255;
    }
    const auto crc = DH3_7SerialClient::crc16(response.data(), response.size() - 2);
    response[response.size() - 2] = crc & 255;
    response.back() = (crc >> 8) ^ (corrupt ? 1 : 0);
    // Responses deliberately arrive as fragments, not one read-sized message.
    for (std::size_t i = 0; i < response.size(); i += 3) {
      ::write(master_, response.data() + i, std::min<std::size_t>(3, response.size() - i));
      std::this_thread::sleep_for(100us);
    }
  }
  int busy_polls{0};
  int master_, slave_;
  std::map<uint16_t, uint16_t> values_, writes_;
  std::mutex mutex_;
  std::atomic_bool running_{true};
  std::thread thread_;
};

bool until(const std::function<bool()>& predicate)
{
  const auto end = std::chrono::steady_clock::now() + 1s;
  do { if (predicate()) { return true; } std::this_thread::sleep_for(5ms); }
  while (std::chrono::steady_clock::now() < end);
  return false;
}

hardware_interface::HardwareComponentInterfaceParams params(Device& device, bool left = false)
{
  hardware_interface::HardwareComponentInterfaceParams params;
  auto& info = params.hardware_info;
  info.name = "dh_test"; info.type = "system";
  info.hardware_parameters = {{"serial_port", device.path}, {"feedback_timeout_ms", "50"}};
  const std::vector<std::string> names{"thumb_joint1", "thumb_joint2", "thumb_joint3",
    "index_joint1", "index_joint2", "middle_joint1", "middle_joint2"};
  const double spans[]{3.14, 3.14, 3.51, 3.14, 3.51, 3.14, 3.51};
  // Reverse component order to prove protocol mapping uses names, not URDF order.
  for (int i = 6; i >= 0; --i) {
    hardware_interface::ComponentInfo joint;
    joint.name = std::string(left ? "left_hand_" : "right_hand_") + names[i];
    joint.type = "joint";
    joint.parameters["angle_at_max"] = std::to_string((left ? -1 : 1) * spans[i]);
    hardware_interface::InterfaceInfo command; command.name = "position";
    joint.command_interfaces.push_back(command);
    for (const auto* name : {"position", "velocity", "effort"}) {
      hardware_interface::InterfaceInfo state; state.name = name;
      joint.state_interfaces.push_back(state);
    }
    info.joints.push_back(joint);
  }
  return params;
}

TEST(DH37Protocol, CapturedSevenPositionFrame)
{
  std::vector<uint8_t> data{7};
  for (int i = 0; i < 7; ++i) { append(data, 0x0208 + i * 7); }
  const std::vector<uint8_t> expected{0x01,0x00,0x17,0x69,0x00,0x11,0x07,
    0x02,0x08,0x02,0x0f,0x02,0x16,0x02,0x1d,0x02,0x24,0x02,0x2b,0x02,0x32,0x62,0x68};
  EXPECT_EQ(DH3_7SerialClient::frame(1,0x69,data), expected);
}

TEST(DH37Protocol, FragmentedReadAndWriteAndLengthVariants)
{
  Device device; DH3_7SerialClient client;
  client.open(device.path,115200,1,100);
  client.write({{0x010c,2500},{0x0125,1234}});
  EXPECT_EQ(client.read({0x0208,0x022b}), (std::vector<uint16_t>{2500,1234}));
  device.inclusive_length = true;
  EXPECT_EQ(client.read({0x0305}), (std::vector<uint16_t>{5000}));
}

TEST(DH37Protocol, RejectsCrcIdCountAndNegativeAck)
{
  Device device; DH3_7SerialClient client; client.open(device.path,115200,1,100);
  device.corrupt = true; EXPECT_THROW(client.read({0x0305}),std::runtime_error);
  device.corrupt = false; device.wrong_id = true; EXPECT_THROW(client.read({0x0305}),std::runtime_error);
  device.wrong_id = false; device.wrong_count = true; EXPECT_THROW(client.read({0x0305}),std::runtime_error);
  device.wrong_count = false; device.negative_ack = true;
  EXPECT_THROW(client.write({{0x010c,2500}}),std::runtime_error);
  EXPECT_EQ(device.get(0x010c),0);
}

TEST(DH37Protocol, BoundedTimeoutAndExclusivePort)
{
  Device device; DH3_7SerialClient client; client.open(device.path,115200,1,30);
  DH3_7SerialClient second; EXPECT_THROW(second.open(device.path,115200,1,30),std::runtime_error);
  device.silent = true;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_THROW(client.read({0x0201}),std::runtime_error);
  EXPECT_LT(std::chrono::steady_clock::now()-start,200ms);
}

TEST(DH37Hardware, AlreadyHomedHoldsFeedbackAndMapsBothSides)
{
  for (const bool left : {false,true}) {
    Device device; device.set(0x0208,2500);
    DH3_7RS485Hardware hardware;
    ASSERT_EQ(hardware.on_init(params(device,left)),hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
    auto states = hardware.on_export_state_interfaces();
    auto commands = hardware.on_export_command_interfaces();
    EXPECT_NEAR(states[6*3]->get_optional().value(),left ? -1.57 : 1.57,1e-6);
    EXPECT_TRUE(std::isnan(states[6*3+2]->get_optional().value()));
    std::this_thread::sleep_for(60ms);
    EXPECT_EQ(device.home_writes,0); EXPECT_EQ(device.position_writes,0);
    EXPECT_EQ(device.get(0x010d),100); EXPECT_EQ(device.get(0x010e),100);
    EXPECT_EQ(device.writes(0x0104),0);
    for (auto& command : commands) { static_cast<void>(command->set_value(0.0)); }
    static_cast<void>(commands[1]->set_value(left ? -1.57 : 1.57)); // protocol axis 6
    ASSERT_EQ(hardware.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.02)),hardware_interface::return_type::OK);
    ASSERT_TRUE(until([&] { return device.get(0x0125)==2500; }));
    ASSERT_TRUE(until([&] {
      hardware.read(rclcpp::Time(0),rclcpp::Duration::from_seconds(.02));
      return std::abs(states[3]->get_optional().value()-(left ? -1.57 : 1.57))<1e-6;
    }));
    EXPECT_EQ(device.get(0x010c),0);
    const auto writes = device.position_writes.load();
    hardware.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.02));
    std::this_thread::sleep_for(60ms); EXPECT_EQ(device.position_writes,writes);
    hardware.on_deactivate(rclcpp_lifecycle::State());
  }
}

TEST(DH37Hardware, SingleHomingAndNeverEnableOrSecondStep)
{
  Device device; device.set(0x0201,0);
  DH3_7RS485Hardware hardware;
  ASSERT_EQ(hardware.on_init(params(device)),hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(device.home_writes,1); EXPECT_EQ(device.get(0x0100),0x2aaa);
  EXPECT_EQ(device.writes(0x0104),0);
  hardware.on_deactivate(rclcpp_lifecycle::State());
  ASSERT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(device.home_writes,1);
  hardware.on_deactivate(rclcpp_lifecycle::State());
}

TEST(DH37Hardware, ExistingFaultPreventsHomingAndMotion)
{
  Device device; device.set(0x0201,0); device.set(0x020b,19);
  DH3_7RS485Hardware hardware;
  ASSERT_EQ(hardware.on_init(params(device)),hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::ERROR);
  EXPECT_EQ(device.home_writes,0); EXPECT_EQ(device.position_writes,0);
}

TEST(DH37Hardware, ZeroMaximumTravelRejectsActivation)
{
  Device device; device.set(0x0305,0);
  DH3_7RS485Hardware hardware;
  ASSERT_EQ(hardware.on_init(params(device)),hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::ERROR);
  EXPECT_EQ(device.position_writes,0);
}

TEST(DH37Hardware, InvalidJointAndPercentageRejectConfiguration)
{
  Device device;
  auto p=params(device); p.hardware_info.hardware_parameters["tool_torque"]="0.1";
  DH3_7RS485Hardware a;
  EXPECT_EQ(a.on_init(p),hardware_interface::CallbackReturn::ERROR);
  p=params(device); p.hardware_info.joints[0].name="unknown";
  DH3_7RS485Hardware b;
  EXPECT_EQ(b.on_init(p),hardware_interface::CallbackReturn::ERROR);
}
TEST(DH37Hardware, AlreadyInitializingMonitorsWithoutResending)
{
  Device device; device.begin_busy(4);
  DH3_7RS485Hardware hardware;
  ASSERT_EQ(hardware.on_init(params(device)),hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(device.home_writes,0);
  hardware.on_deactivate(rclcpp_lifecycle::State());
}

TEST(DH37Hardware, HomingTimeoutNeverResends)
{
  Device device; device.set(0x0201,0); device.never_home=true;
  auto p=params(device); p.hardware_info.hardware_parameters["homing_timeout_ms"]="200";
  DH3_7RS485Hardware hardware;
  ASSERT_EQ(hardware.on_init(p),hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::ERROR);
  EXPECT_EQ(device.home_writes,1); EXPECT_EQ(device.position_writes,0);
}

TEST(DH37Hardware, LostInitializationSuppressesPendingMotion)
{
  Device device; DH3_7RS485Hardware hardware;
  ASSERT_EQ(hardware.on_init(params(device)),hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
  auto commands=hardware.on_export_command_interfaces();
  device.set(0x0201,0);
  static_cast<void>(commands[6]->set_value(1.57));
  hardware.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.02));
  ASSERT_TRUE(until([&] {
    return hardware.read(rclcpp::Time(0),rclcpp::Duration::from_seconds(.02))==hardware_interface::return_type::ERROR;
  }));
  EXPECT_EQ(device.position_writes,0);
  hardware.on_deactivate(rclcpp_lifecycle::State());
}

TEST(DH37Hardware, NonFiniteCommandStopsWorkerAndErrorClosesPort)
{
  Device device; DH3_7RS485Hardware hardware;
  ASSERT_EQ(hardware.on_init(params(device)),hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
  auto commands=hardware.on_export_command_interfaces();
  static_cast<void>(commands[0]->set_value(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_EQ(hardware.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.02)),hardware_interface::return_type::ERROR);
  EXPECT_EQ(hardware.on_error(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(device.position_writes,0);
  DH3_7SerialClient reopened;
  EXPECT_NO_THROW(reopened.open(device.path,115200,1,50));
}

}
