// Copyright (c) 2025 b»robotized
// All rights reserved.
//
// Proprietary License
//
// Unauthorized copying of this file, via any medium is strictly prohibited.
// The file is considered confidential
//
// Adapted for <Insert_Company_Name> that received unlimited, worldwide
// use and change right, except distributing this library separately
// of their product.

#ifndef KASSOW_KORD_HARDWARE_INTERFACE__KASSOW_KORD_HARDWARE_INTERFACE_HPP_
#define KASSOW_KORD_HARDWARE_INTERFACE__KASSOW_KORD_HARDWARE_INTERFACE_HPP_

#include <kord/api/kord.h>
#include <kord/api/kord_control_interface.h>
#include <kord/api/kord_io_request.h>
#include <kord/api/kord_receive_interface.h>
#include <kord/utils/utils.h>
#include <kord/version.h>

#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "kassow_kord_hardware_interface/kassow_ros_services.hpp"
#include "kassow_kord_hardware_interface/kord_flags.hpp"
#include "kassow_kord_hardware_interface/kord_services.hpp"
#include "kassow_kord_hardware_interface/robot_flags.hpp"

namespace kassow_kord_hardware_interface
{
const size_t KORD_JOINT_COUNT = 7;
const size_t KORD_INPUT_COUNT = 64;
const size_t KORD_OUTPUT_COUNT = 64;
// TCP pose in the order of kord-api: position x, y, z and orientation quaternion w, x, y, z
const size_t KORD_TCP_POSE_SIZE = 7;

/// Digital output commands as bitfields. The mask selects the outputs that have a command.
struct DigitalOutputCommands
{
  uint64_t values = 0;
  uint64_t mask = 0;

  bool operator==(const DigitalOutputCommands & other) const
  {
    return values == other.values && mask == other.mask;
  }
};

class KassowKordHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(KassowKordHardwareInterface)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /// @brief Reads the CBun version from the robot, logs it and warns if it differs from kord-api.
  /// A version that cannot be read does not stop the configuration.
  void check_kord_versions();
  RobotFlags read_robot_flags();
  void log_flags(const char * event, bool only_on_change);
  bool clean_alarms();
  void read_digital_io();
  void update_digital_output_request();
  void process_ros_services();
  DigitalOutputCommands get_digital_output_commands() const;
  void write_digital_outputs();
  double get_max_joint_velocity() const;

  std::shared_ptr<kr2::kord::KordCore> kord_;
  std::unique_ptr<kr2::kord::ControlInterface> ctl_iface_;
  std::unique_ptr<kr2::kord::ReceiverInterface> rcv_iface_;

  std::array<std::string, KORD_JOINT_COUNT> joint_position_itfs_;
  std::array<std::string, KORD_JOINT_COUNT> joint_velocity_itfs_;
  std::array<std::string, KORD_JOINT_COUNT> joint_acceleration_itfs_;
  std::array<std::string, KORD_JOINT_COUNT> joint_effort_itfs_;

  std::array<double, KORD_JOINT_COUNT> position_states{};
  std::array<double, KORD_JOINT_COUNT> velocity_states{};
  std::array<double, KORD_JOINT_COUNT> acceleration_states{};
  std::array<double, KORD_JOINT_COUNT> torque_states{};

  std::array<double, KORD_JOINT_COUNT> position_cmds{};
  std::array<double, KORD_JOINT_COUNT> velocity_cmds{};
  std::array<double, KORD_JOINT_COUNT> acceleration_cmds{};

  std::array<std::string, KORD_INPUT_COUNT> digital_inputs_itfs_;
  std::array<std::string, KORD_OUTPUT_COUNT> digital_outputs_itfs_;

  // TCP pose state interfaces. Empty if the description has no TCP pose sensor.
  std::array<std::string, KORD_TCP_POSE_SIZE> tcp_pose_itfs_;
  bool has_tcp_pose_ = false;

  // Digital outputs: the request in progress, the commands it was made from, and the last commands
  // that need no more requests.
  KordDigitalOutputService digital_output_service_;
  DigitalOutputCommands output_commands_requested_;
  DigitalOutputCommands output_commands_handled_;
  double io_request_timeout_ = 1.0;  // s
  size_t io_request_timeout_ticks_ = 0;
  std::string outputs_unchanged_;  // for the log, memory reserved in on_init()
  /// BEGIN 3.0.1 to 3.0.6 SUPPORT ///

  // Digital IO of a KORD CBun older than 3.1.0. To remove the support, delete all blocks with these
  // markers in the include and src folders.
  void set_use_cbun_3_0(bool use);
  bool use_cbun_3_0_ = false;
  std::array<std::string, KORD_OUTPUT_COUNT> digital_outputs_itfs_3_1_;
  /// END 3.0.1 to 3.0.6 SUPPORT ///

  std::string ip_address;
  int session_id;
  int port;
  int waitSync_timeout_ms;

  std::unique_ptr<KassowRosServices> ros_services_;
  size_t update_rate_ = 500;

  // Motion, safety, button, HW and alarm flags at the last log. The start value forces a log.
  std::array<unsigned int, 5> flags_logged_{~0u, ~0u, ~0u, ~0u, ~0u};
  bool skip_jcontrol_ = false;

  // Logs the status flags and the alarm clearing at INFO level.
  bool logging_verbose_ = true;

  // Set at the first tripped flag and cleared in on_activate(). The async worker can overwrite a
  // DEACTIVATE result before the controller manager reads it, so write() returns it again.
  bool deactivate_latched_ = false;
};

}  // namespace kassow_kord_hardware_interface

#endif  // KASSOW_KORD_HARDWARE_INTERFACE__KASSOW_KORD_HARDWARE_INTERFACE_HPP_
