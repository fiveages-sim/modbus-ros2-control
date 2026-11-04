#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include "modbus_ros2_control/communicator/dh_3_7_serial_client.h"

namespace modbus_ros2_control
{
class DH3_7RS485Hardware : public hardware_interface::SystemInterface
{
public:
  ~DH3_7RS485Hardware() override;
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override;
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> on_export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration&) override;
  hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override;

private:
  using Joints = std::array<double, 7>;
  using Raw = std::array<uint16_t, 7>;
  void stop();
  void initialize_hand();
  std::vector<uint16_t> device_status();
  void check_faults(const std::vector<uint16_t>& status) const;
  Joints read_positions();
  void set_percentage(uint16_t first_register, uint16_t value);
  void worker();
  void tool_parameters();
  rcl_interfaces::msg::SetParametersResult update_tool_parameters(
    const std::vector<rclcpp::Parameter>& parameters);

  DH3_7SerialClient client_;
  std::string port_{"/dev/ttyUSB0"};
  int baudrate_{115200};
  uint8_t slave_id_{1};
  int timeout_ms_{50};
  int period_ms_{20};
  int homing_timeout_ms_{90000};
  int stale_timeout_ms_{500};
  std::vector<std::string> joint_names_;
  std::array<std::size_t, 7> axis_to_joint_{};
  Joints endpoints_{};  // signed angle at maximum travel, indexed by protocol axis
  Raw maxima_{};
  Joints positions_{}, velocities_{}, efforts_{}, commands_{};
  Joints feedback_{}, previous_feedback_{};
  std::chrono::steady_clock::time_point feedback_time_{}, previous_feedback_time_{};
  uint64_t feedback_sequence_{0}, state_sequence_{0};
  Raw pending_{};
  bool pending_valid_{false};
  double tool_velocity_{1.0}, tool_torque_{1.0};
  uint16_t applied_speed_{100}, applied_force_{100};
  std::mutex command_mutex_, feedback_mutex_;
  std::condition_variable wake_;
  std::atomic_bool running_{false}, failed_{false};
  std::thread thread_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
};
}  // namespace modbus_ros2_control
