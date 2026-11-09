#include "modbus_ros2_control/hands/dh/dh_3_7_rs485_hardware.h"
#include "modbus_ros2_control/communicator/usb_serial_latency.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace modbus_ros2_control
{
namespace
{
constexpr const char* kNames[] = {"thumb_joint1", "thumb_joint2", "thumb_joint3",
  "index_joint1", "index_joint2", "middle_joint1", "middle_joint2"};
const auto logger = rclcpp::get_logger("DH3_7RS485Hardware");
std::vector<uint16_t> registers(uint16_t first, uint16_t stride)
{
  std::vector<uint16_t> result;
  for (uint16_t i = 0; i < 7; ++i) { result.push_back(first + stride * i); }
  return result;
}
bool suffix(const std::string& name, const std::string& base)
{
  return name == base || (name.size() > base.size() &&
    name.compare(name.size() - base.size(), base.size(), base) == 0 &&
    name[name.size() - base.size() - 1] == '_');
}
}

DH3_7RS485Hardware::~DH3_7RS485Hardware() { stop(); }

hardware_interface::CallbackReturn DH3_7RS485Hardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams& params)
{
  if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    const auto param = [this](const std::string& key, const std::string& fallback) {
      const auto it = info_.hardware_parameters.find(key);
      return it == info_.hardware_parameters.end() ? fallback : it->second;
    };
    port_ = param("serial_port", port_);
    baudrate_ = std::stoi(param("baudrate", "115200"));
    const int id = std::stoi(param("slave_id", "1"), nullptr, 0);
    if (id < 1 || id > 254) { throw std::invalid_argument("slave_id must be 1..254"); }
    slave_id_ = static_cast<uint8_t>(id);
    timeout_ms_ = std::stoi(param("feedback_timeout_ms", "50"));
    period_ms_ = std::stoi(param("background_period_ms", "20"));
    homing_timeout_ms_ = std::stoi(param("homing_timeout_ms", "90000"));
    stale_timeout_ms_ = std::stoi(param("feedback_stale_timeout_ms", "500"));
    tool_velocity_ = std::stod(param("tool_velocity", "1.0"));
    tool_torque_ = std::stod(param("tool_torque", "1.0"));
    if (timeout_ms_ <= 0 || period_ms_ <= 0 || homing_timeout_ms_ <= 0 ||
        stale_timeout_ms_ <= timeout_ms_ || !std::isfinite(tool_velocity_) ||
        !std::isfinite(tool_torque_) || tool_velocity_ < .01 || tool_velocity_ > 1 ||
        tool_torque_ < .2 || tool_torque_ > 1) {
      throw std::invalid_argument("Invalid DH-3-7 timing or tool percentage parameter");
    }
    if (info_.joints.size() != 7) { throw std::invalid_argument("DH-3-7 requires seven joints"); }
    std::array<bool, 7> found{};
    for (std::size_t j = 0; j < 7; ++j) {
      const auto& joint = info_.joints[j];
      joint_names_.push_back(joint.name);
      if (joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != "position") {
        throw std::invalid_argument("DH-3-7 requires only position command interfaces");
      }
      for (const auto* interface : {"position", "velocity", "effort"}) {
        if (std::none_of(joint.state_interfaces.begin(), joint.state_interfaces.end(),
          [interface](const auto& state) { return state.name == interface; })) {
          throw std::invalid_argument("DH-3-7 requires position/velocity/effort state interfaces");
        }
      }
      bool matched = false;
      for (std::size_t axis = 0; axis < 7; ++axis) {
        if (!suffix(joint.name, kNames[axis])) { continue; }
        if (found[axis]) { throw std::invalid_argument("Duplicate DH-3-7 axis mapping"); }
        found[axis] = matched = true;
        axis_to_joint_[axis] = j;
        endpoints_[axis] = std::stod(joint.parameters.at("angle_at_max"));
        if (!std::isfinite(endpoints_[axis]) || endpoints_[axis] == 0) {
          throw std::invalid_argument("Invalid angle_at_max");
        }
      }
      if (!matched) { throw std::invalid_argument("Unknown DH-3-7 joint: " + joint.name); }
    }
    efforts_.fill(std::numeric_limits<double>::quiet_NaN());
    tool_parameters();
    RCLCPP_INFO(logger, "Configured DH-3-7 hardware: port=%s, baudrate=%d, id=%u",
      port_.c_str(), baudrate_, static_cast<unsigned>(slave_id_));
    return hardware_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "Configuration failed: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
}

void DH3_7RS485Hardware::tool_parameters()
{
  const auto node = get_node();
  if (!node) { return; }
  node->declare_parameter<double>("tool_velocity", tool_velocity_);
  node->declare_parameter<double>("tool_torque", tool_torque_);
  parameter_callback_ = node->add_on_set_parameters_callback(
    [this](const auto& params) { return update_tool_parameters(params); });
}

rcl_interfaces::msg::SetParametersResult DH3_7RS485Hardware::update_tool_parameters(
  const std::vector<rclcpp::Parameter>& parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  std::lock_guard<std::mutex> lock(command_mutex_);
  double speed = tool_velocity_, force = tool_torque_;
  for (const auto& parameter : parameters) {
    const auto& name = parameter.get_name();
    if (name != "tool_velocity" && name != "tool_torque") { continue; }
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      result.successful = false; result.reason = name + " must be a double"; return result;
    }
    const double value = parameter.as_double();
    const double lower = name == "tool_velocity" ? .01 : .2;
    if (!std::isfinite(value) || value < lower || value > 1) {
      result.successful = false;
      result.reason = name + " must be in [" + std::to_string(lower) + ", 1.0]";
      return result;
    }
    if (name == "tool_velocity") { speed = value; } else { force = value; }
  }
  tool_velocity_ = speed; tool_torque_ = force;
  return result;
}

std::vector<uint16_t> DH3_7RS485Hardware::device_status()
{
  std::vector<uint16_t> addresses{0x0200, 0x0201, 0x0205};
  for (auto addr : registers(0x0207, 7)) { addresses.push_back(addr); }
  for (auto addr : registers(0x020b, 7)) { addresses.push_back(addr); }
  return client_.read(addresses);
}

void DH3_7RS485Hardware::check_faults(const std::vector<uint16_t>& status) const
{
  if (status.at(0)) { throw std::runtime_error("DH-3-7 main fault " + std::to_string(status[0])); }
  for (std::size_t i = 0; i < 7; ++i) {
    if (status.at(10 + i)) {
      throw std::runtime_error("DH-3-7 axis " + std::to_string(i + 1) +
        " fault " + std::to_string(status[10 + i]));
    }
  }
}

void DH3_7RS485Hardware::initialize_hand()
{
  auto status = device_status();
  check_faults(status);
  if (status[1] != 0x1555) {
    bool initializing = false;
    for (int i = 0; i < 7; ++i) { initializing |= ((status[1] >> (2 * i)) & 3) == 2; }
    if (!initializing) {
      client_.write({{0x0100, 0x2aaa}});
      RCLCPP_INFO(logger, "Sent single power-on homing command 0x2AAA (no enable or second step)");
    } else { RCLCPP_INFO(logger, "Homing already in progress; monitoring without resending"); }
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(homing_timeout_ms_);
    auto stable = std::chrono::steady_clock::time_point{};
    while (true) {
      status = device_status();
      check_faults(status);
      const bool complete = status[1] == 0x1555 &&
        std::all_of(status.begin() + 3, status.begin() + 10, [](auto value) { return value == 1; });
      const auto now = std::chrono::steady_clock::now();
      if (complete) {
        if (stable == std::chrono::steady_clock::time_point{}) { stable = now; }
        if (now - stable >= std::chrono::seconds(1)) { break; }
      } else { stable = {}; }
      if (now >= deadline) { throw std::runtime_error("DH-3-7 homing timeout; no command retried"); }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  } else { RCLCPP_INFO(logger, "Already initialized: homing skipped"); }
  const auto maximum = client_.read(registers(0x0305, 1));
  for (std::size_t i = 0; i < 7; ++i) {
    if (maximum[i] == 0 || maximum[i] > 32767) { throw std::runtime_error("Invalid maximum travel"); }
    maxima_[i] = maximum[i];
  }
}

void DH3_7RS485Hardware::set_percentage(uint16_t first_register, uint16_t value)
{
  std::vector<std::pair<uint16_t, uint16_t>> values;
  for (auto addr : registers(first_register, 5)) { values.emplace_back(addr, value); }
  client_.write(values);
  const auto readback = client_.read(registers(first_register, 5));
  if (!std::all_of(readback.begin(), readback.end(), [value](auto v) { return v == value; })) {
    throw std::runtime_error("DH-3-7 percentage readback mismatch");
  }
}

DH3_7RS485Hardware::Joints DH3_7RS485Hardware::read_positions()
{
  std::vector<uint16_t> addresses{0x0200, 0x0201};
  for (auto address : registers(0x0208, 7)) { addresses.push_back(address); }
  const auto response = client_.read(addresses);
  if (response[0] || response[1] != 0x1555) {
    throw std::runtime_error("DH-3-7 fault or lost initialization in position feedback");
  }
  const std::vector<uint16_t> raw(response.begin() + 2, response.end());
  Joints positions{};
  for (std::size_t i = 0; i < 7; ++i) {
    const int value = raw[i] <= 32767 ? raw[i] : static_cast<int>(raw[i]) - 65536;
    positions[axis_to_joint_[i]] = endpoints_[i] *
      static_cast<double>(std::clamp(value, 0, static_cast<int>(maxima_[i]))) / maxima_[i];
  }
  return positions;
}

hardware_interface::CallbackReturn DH3_7RS485Hardware::on_activate(const rclcpp_lifecycle::State&)
{
  try {
    stop(); failed_.store(false);
    configure_usb_serial_latency(port_);
    client_.open(port_, baudrate_, slave_id_, timeout_ms_);
    initialize_hand();
    uint16_t speed, force;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      speed = static_cast<uint16_t>(std::lround(tool_velocity_ * 100));
      force = static_cast<uint16_t>(std::lround(tool_torque_ * 100));
    }
    set_percentage(0x010d, speed); set_percentage(0x010e, force);
    applied_speed_ = speed; applied_force_ = force;
    positions_ = commands_ = feedback_ = previous_feedback_ = read_positions();
    velocities_.fill(0);
    feedback_time_ = previous_feedback_time_ = std::chrono::steady_clock::now();
    feedback_sequence_ = state_sequence_ = 0;
    { std::lock_guard<std::mutex> lock(command_mutex_); pending_valid_ = false; }
    running_.store(true);
    thread_ = std::thread(&DH3_7RS485Hardware::worker, this);
    return hardware_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger, "Activation failed: %s", e.what());
    stop(); return hardware_interface::CallbackReturn::ERROR;
  }
}

void DH3_7RS485Hardware::stop()
{
  running_.store(false); wake_.notify_all();
  if (thread_.joinable()) { thread_.join(); }
  client_.close();
}

hardware_interface::CallbackReturn DH3_7RS485Hardware::on_deactivate(const rclcpp_lifecycle::State&)
{
  stop(); return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DH3_7RS485Hardware::on_error(const rclcpp_lifecycle::State&)
{
  stop(); return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DH3_7RS485Hardware::on_shutdown(const rclcpp_lifecycle::State&)
{
  stop(); return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface::ConstSharedPtr>
DH3_7RS485Hardware::on_export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> result;
  for (std::size_t i = 0; i < 7; ++i) {
    result.push_back(std::make_shared<hardware_interface::StateInterface>(joint_names_[i], "position", &positions_[i]));
    result.push_back(std::make_shared<hardware_interface::StateInterface>(joint_names_[i], "velocity", &velocities_[i]));
    result.push_back(std::make_shared<hardware_interface::StateInterface>(joint_names_[i], "effort", &efforts_[i]));
  }
  return result;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
DH3_7RS485Hardware::on_export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> result;
  for (std::size_t i = 0; i < 7; ++i) {
    result.push_back(std::make_shared<hardware_interface::CommandInterface>(joint_names_[i], "position", &commands_[i]));
  }
  return result;
}

hardware_interface::return_type DH3_7RS485Hardware::read(const rclcpp::Time&, const rclcpp::Duration&)
{
  if (failed_.load() || !running_.load()) { return hardware_interface::return_type::ERROR; }
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  if (std::chrono::steady_clock::now() - feedback_time_ > std::chrono::milliseconds(stale_timeout_ms_)) {
    failed_.store(true); running_.store(false); wake_.notify_all();
    return hardware_interface::return_type::ERROR;
  }
  if (state_sequence_ != feedback_sequence_) {
    const double dt = std::chrono::duration<double>(feedback_time_ - previous_feedback_time_).count();
    for (std::size_t i = 0; i < 7; ++i) {
      positions_[i] = feedback_[i];
      velocities_[i] = dt > 0 ? (feedback_[i] - previous_feedback_[i]) / dt : 0;
    }
    previous_feedback_ = feedback_; previous_feedback_time_ = feedback_time_;
    state_sequence_ = feedback_sequence_;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DH3_7RS485Hardware::write(const rclcpp::Time&, const rclcpp::Duration&)
{
  if (failed_.load() || !running_.load()) { return hardware_interface::return_type::ERROR; }
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    if (std::chrono::steady_clock::now() - feedback_time_ > std::chrono::milliseconds(stale_timeout_ms_)) {
      failed_.store(true); running_.store(false); wake_.notify_all();
      return hardware_interface::return_type::ERROR;
    }
  }
  Raw next{};
  for (std::size_t axis = 0; axis < 7; ++axis) {
    const double q = commands_[axis_to_joint_[axis]];
    if (!std::isfinite(q)) {
      failed_.store(true); running_.store(false); wake_.notify_all();
      return hardware_interface::return_type::ERROR;
    }
    next[axis] = static_cast<uint16_t>(std::lround(
      std::clamp(q / endpoints_[axis], 0.0, 1.0) * maxima_[axis]));
  }
  { std::lock_guard<std::mutex> lock(command_mutex_); pending_ = next; pending_valid_ = true; }
  return hardware_interface::return_type::OK;
}

void DH3_7RS485Hardware::worker()
{
  Raw last{};
  // Hold the measured position on activation; do not transmit default zeros.
  for (std::size_t i = 0; i < 7; ++i) {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    last[i] = static_cast<uint16_t>(std::lround(feedback_[axis_to_joint_[i]] / endpoints_[i] * maxima_[i]));
  }
  uint16_t last_speed = applied_speed_, last_force = applied_force_;
  auto next_status = std::chrono::steady_clock::now();
  int failures = 0;
  while (running_.load()) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(period_ms_);
    try {
      const auto positions = read_positions();
      { std::lock_guard<std::mutex> lock(feedback_mutex_);
        feedback_ = positions; feedback_time_ = std::chrono::steady_clock::now(); ++feedback_sequence_; }
      if (std::chrono::steady_clock::now() >= next_status) {
        const auto status = device_status(); check_faults(status);
        if (status[1] != 0x1555) { throw std::runtime_error("DH-3-7 lost initialization; reactivate to home"); }
        next_status = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      }
      Raw command; bool valid; uint16_t speed, force;
      { std::lock_guard<std::mutex> lock(command_mutex_);
        command = pending_; valid = pending_valid_;
        speed = static_cast<uint16_t>(std::lround(tool_velocity_ * 100));
        force = static_cast<uint16_t>(std::lround(tool_torque_ * 100)); }
      if (speed != last_speed) { set_percentage(0x010d, speed); last_speed = speed; }
      if (force != last_force) { set_percentage(0x010e, force); last_force = force; }
      if (valid && command != last) {
        std::vector<std::pair<uint16_t, uint16_t>> values;
        for (uint16_t i = 0; i < 7; ++i) { values.emplace_back(0x010c + 5 * i, command[i]); }
        client_.write(values); last = command;
      }
      failures = 0;
    } catch (const std::exception& e) {
      RCLCPP_ERROR(logger, "DH-3-7 communication/status error: %s", e.what());
      if (++failures >= 3) { failed_.store(true); running_.store(false); break; }
    }
    std::unique_lock<std::mutex> lock(command_mutex_);
    wake_.wait_until(lock, deadline, [this] { return !running_.load(); });
  }
}
}  // namespace modbus_ros2_control
PLUGINLIB_EXPORT_CLASS(modbus_ros2_control::DH3_7RS485Hardware, hardware_interface::SystemInterface)
