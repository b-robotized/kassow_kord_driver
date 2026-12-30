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

#include "kassow_kord_hardware_interface/kassow_kord_hardware_interface.hpp"

#include <kord/protocol/RequestResponses/ResponseGetVersion.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "kassow_kord_hardware_interface/bit_helpers.hpp"
#include "kassow_kord_hardware_interface/kord_version.hpp"
#include "rclcpp/rclcpp.hpp"

/**
 * \file kassow_kord_hardware_interface.cpp
 * \brief Hardware interface for Kassow Kord robots using the kord-api.
 * params:
 *   - ip_address (string, required): IP address of the robot controller.
 *   - port (int, required): Port number for Kord connection.
 *   - session_id (int, required): Kord session ID.
 *   - waitSync_timeout_ms (int, required): Timeout of the KORD synchronization, in ms.
 *   - io_request_timeout (double, optional, default 1.0): Timeout of a digital output change, in s.
 *   - logging_verbose (bool, optional, default true): Log the status flags and the clear requests.
 */
namespace kassow_kord_hardware_interface
{

double KassowKordHardwareInterface::get_max_joint_velocity() const
{
  double max_vel = 0.0;
  for (size_t i = 0; i < KORD_JOINT_COUNT; ++i)
  {
    double v = std::abs(velocity_states[i]);
    if (v > max_vel)
    {
      max_vel = v;
    }
  }
  return max_vel;
}

hardware_interface::CallbackReturn KassowKordHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  auto & hw_params = info_.hardware_parameters;

  if (hw_params.find("ip_address") != hw_params.end())
  {
    ip_address = hw_params.at("ip_address");
  }
  else
  {
    RCLCPP_FATAL(get_logger(), "Parameter 'ip_address' is required but not provided");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (hw_params.find("port") != hw_params.end())
  {
    port = std::stoi(hw_params.at("port"));
  }
  else
  {
    RCLCPP_FATAL(get_logger(), "Parameter 'port' is required but not provided");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (hw_params.find("session_id") != hw_params.end())
  {
    session_id = std::stoi(hw_params.at("session_id"));
  }
  else
  {
    RCLCPP_FATAL(get_logger(), "Parameter 'session_id' is required but not provided");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (hw_params.find("waitSync_timeout_ms") != hw_params.end())
  {
    waitSync_timeout_ms = std::stoi(hw_params.at("waitSync_timeout_ms"));
  }
  else
  {
    RCLCPP_FATAL(get_logger(), "Parameter 'waitSync_timeout_ms' is required but not provided");
    return hardware_interface::CallbackReturn::ERROR;
  }

  logging_verbose_ = hw_params.find("logging_verbose") == hw_params.end() ||
                     hardware_interface::parse_bool(hw_params.at("logging_verbose"));

  if (hw_params.find("io_request_timeout") != hw_params.end())
  {
    io_request_timeout_ = hardware_interface::stod(hw_params.at("io_request_timeout"));
  }
  if (!(io_request_timeout_ > 0.0))
  {
    RCLCPP_FATAL(get_logger(), "Parameter 'io_request_timeout' must be greater than 0");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != KORD_JOINT_COUNT)
  {
    RCLCPP_FATAL(
      get_logger(),
      "KassowKordHardwareInterface requires exactly 7 joints defined in the URDF/hardware config.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  size_t joint_index = 0;
  for (const hardware_interface::ComponentInfo & joint : info_.joints)
  {
    if (joint.command_interfaces.size() != 3)
    {
      RCLCPP_FATAL(
        get_logger(),
        "Joint '%s' command interface invalid. Expected exactly three command interfaces.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    int required_interfaces = 0;

    for (const auto & command_interface : joint.command_interfaces)
    {
      if (
        command_interface.name == hardware_interface::HW_IF_POSITION ||
        command_interface.name == hardware_interface::HW_IF_VELOCITY ||
        command_interface.name == hardware_interface::HW_IF_ACCELERATION)
      {
        if (++required_interfaces == 3)
        {
          break;
        }
      }
    }

    if (required_interfaces != 3)
    {
      RCLCPP_FATAL(
        get_logger(),
        "Joint '%s' missing required state interfaces. Expected position, velocity, and "
        "acceleration.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 4)
    {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' state interface invalid. Expected exactly four state interfaces.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    required_interfaces = 0;

    for (const auto & state_interface : joint.state_interfaces)
    {
      if (
        state_interface.name == hardware_interface::HW_IF_POSITION ||
        state_interface.name == hardware_interface::HW_IF_VELOCITY ||
        state_interface.name == hardware_interface::HW_IF_ACCELERATION ||
        state_interface.name == hardware_interface::HW_IF_EFFORT)
      {
        if (++required_interfaces == 4)
        {
          break;
        }
      }
    }

    if (required_interfaces != 4)
    {
      RCLCPP_FATAL(
        get_logger(),
        "Joint '%s' missing required state interfaces. Expected position, velocity, acceleration, "
        "and effort.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    joint_position_itfs_[joint_index] = joint.name + "/" + hardware_interface::HW_IF_POSITION;
    joint_velocity_itfs_[joint_index] = joint.name + "/" + hardware_interface::HW_IF_VELOCITY;
    joint_acceleration_itfs_[joint_index] =
      joint.name + "/" + hardware_interface::HW_IF_ACCELERATION;
    joint_effort_itfs_[joint_index] = joint.name + "/" + hardware_interface::HW_IF_EFFORT;
    joint_index++;
  }

  size_t bit_index;
  std::string io_type;
  RCLCPP_INFO(get_logger(), "Found %zu GPIO component(s) in hardware info", info_.gpios.size());
  for (const hardware_interface::ComponentInfo & gpio : info_.gpios)
  {
    RCLCPP_INFO(
      get_logger(), "GPIO component: '%s' — %zu state interface(s)", gpio.name.c_str(),
      gpio.state_interfaces.size());
    for (const auto & state_io : gpio.state_interfaces)
    {
      RCLCPP_INFO(get_logger(), "  state_interface name: '%s'", state_io.name.c_str());
      if (state_io.parameters.count("bit_index"))
      {
        bit_index = stoi(state_io.parameters.at("bit_index"));
        RCLCPP_INFO(get_logger(), "  bit_index: %zu", bit_index);

        if (state_io.parameters.count("io_type"))
        {
          io_type = state_io.parameters.at("io_type");
          RCLCPP_INFO(get_logger(), "  io_type: '%s'", io_type.c_str());
          if (io_type == "input")
          {
            if (bit_index >= KORD_INPUT_COUNT)
            {
              RCLCPP_ERROR(
                get_logger(),
                "state_interface '%s' has out-of-range bit_index %zu for input (max %zu)",
                state_io.name.c_str(), bit_index, KORD_INPUT_COUNT - 1);
              return hardware_interface::CallbackReturn::ERROR;
            }
            digital_inputs_itfs_[bit_index] = gpio.name + "/" + state_io.name;
            RCLCPP_INFO(
              get_logger(), "Current gpio state interface for input %lu is: %s", bit_index,
              digital_inputs_itfs_[bit_index].c_str());
          }
          else if (io_type == "output")
          {
            if (bit_index >= KORD_OUTPUT_COUNT)
            {
              RCLCPP_ERROR(
                get_logger(),
                "state_interface '%s' has out-of-range bit_index %zu for output (max %zu)",
                state_io.name.c_str(), bit_index, KORD_OUTPUT_COUNT - 1);
              return hardware_interface::CallbackReturn::ERROR;
            }
            digital_outputs_itfs_[bit_index] = gpio.name + "/" + state_io.name;
            RCLCPP_INFO(
              get_logger(), "Current gpio state interface for output %lu is: %s", bit_index,
              digital_outputs_itfs_[bit_index].c_str());
          }
          else
          {
            RCLCPP_ERROR(
              get_logger(), "Unknown io_type for state_interface '%s'", state_io.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
          }
        }
        else
        {
          RCLCPP_ERROR(
            get_logger(), "state_interface '%s' is missing required parameter 'io_type'",
            state_io.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
      }
      else
      {
        RCLCPP_ERROR(
          get_logger(), "state_interface '%s' is missing required parameter 'bit_index'",
          state_io.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
  }

  size_t names_size = 0;
  for (const auto & name : digital_outputs_itfs_)
  {
    names_size += name.size() + 1;
  }
  outputs_unchanged_.reserve(names_size);

  // Optional TCP pose sensor. The interface names are the same as in the UR driver.
  const std::array<std::string, KORD_TCP_POSE_SIZE> tcp_pose_names = {
    "position.x",    "position.y",    "position.z",   "orientation.w",
    "orientation.x", "orientation.y", "orientation.z"};
  for (const hardware_interface::ComponentInfo & sensor : info_.sensors)
  {
    for (size_t i = 0; i < KORD_TCP_POSE_SIZE; ++i)
    {
      const bool found = std::any_of(
        sensor.state_interfaces.begin(), sensor.state_interfaces.end(),
        [&](const auto & itf) { return itf.name == tcp_pose_names[i]; });
      if (!found)
      {
        RCLCPP_ERROR(
          get_logger(), "Sensor '%s' has no state interface '%s'. Expected a TCP pose sensor.",
          sensor.name.c_str(), tcp_pose_names[i].c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      tcp_pose_itfs_[i] = sensor.name + "/" + tcp_pose_names[i];
    }
    has_tcp_pose_ = true;
    RCLCPP_INFO(get_logger(), "TCP pose is exported as sensor '%s'", sensor.name.c_str());
  }

  kord_ = std::shared_ptr<kr2::kord::KordCore>(
    new kr2::kord::KordCore(ip_address, port, session_id, kr2::kord::UDP_CLIENT));

  ctl_iface_ = std::make_unique<kr2::kord::ControlInterface>(kord_);
  rcv_iface_ = std::make_unique<kr2::kord::ReceiverInterface>(kord_);

  RCLCPP_INFO(
    get_logger(), "KassowKordHardwareInterface on_init completed for %zu joints", KORD_JOINT_COUNT);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn KassowKordHardwareInterface::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Called from the RT loop: pause the services thread, but do not join it.
  if (ros_services_)
  {
    ros_services_->pause();
  }
  digital_output_service_.abort();
  digital_output_service_.reset();
  kord_->disconnect();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn KassowKordHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up KassowKordHardwareInterface...");

  if (!clean_alarms())
  {
    RCLCPP_DEBUG(get_logger(), "clean_alarms() returned false during cleanup");
  }

  if (ros_services_)
  {
    ros_services_->pause();
  }
  kord_->disconnect();

  RCLCPP_INFO(get_logger(), "Successfully cleaned up");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn KassowKordHardwareInterface::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Shutting down KassowKordHardwareInterface...");
  if (ros_services_)
  {
    ros_services_->stop();
    ros_services_.reset();
  }
  kord_->disconnect();
  RCLCPP_INFO(get_logger(), "Successfully shut down!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn KassowKordHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(
    get_logger(), "Connecting to Kassow Kord robot at ip %s | port %d | session id %d",
    ip_address.c_str(), port, session_id);
  if (!kord_->connect())
  {
    RCLCPP_FATAL(get_logger(), "Failed to connect to Kassow Kord robot.");
    return hardware_interface::CallbackReturn::ERROR;
  }
  check_kord_versions();

  // The services thread is created once and runs until on_shutdown. It starts paused.
  if (!ros_services_)
  {
    update_rate_ = info_.rw_rate > 0 ? info_.rw_rate : update_rate_;
    ros_services_ = std::make_unique<KassowRosServices>(info_.name + "_services", update_rate_);
    ros_services_->start();
  }
  io_request_timeout_ticks_ =
    static_cast<size_t>(std::ceil(io_request_timeout_ * static_cast<double>(update_rate_)));

  RCLCPP_INFO(get_logger(), "KassowKordHardwareInterface configured and connected");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn KassowKordHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  rcv_iface_->fetchData();
  log_flags("Activation start", false);

  try
  {
    if (!clean_alarms())
    {
      RCLCPP_FATAL(get_logger(), "Failed to reset alarms to Kassow Kord robot.");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(get_logger(), "Exception while resetting alarms: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  rcv_iface_->fetchData();
  log_flags("Alarms cleared", false);

  if (const RobotFlags flags = read_robot_flags(); !flags.commands_allowed())
  {
    RCLCPP_ERROR(get_logger(), "Cannot activate. %s", flags.to_string().c_str());
    return hardware_interface::CallbackReturn::FAILURE;
  }
  deactivate_latched_ = false;

  // The first commands hold the current pose of the robot.
  position_states = rcv_iface_->getJoint(kr2::kord::ReceiverInterface::EJointValue::S_ACTUAL_Q);
  velocity_states = rcv_iface_->getJoint(kr2::kord::ReceiverInterface::EJointValue::S_ACTUAL_QD);
  acceleration_states =
    rcv_iface_->getJoint(kr2::kord::ReceiverInterface::EJointValue::S_SENSED_ACCELERATIONS);
  torque_states = rcv_iface_->getJoint(kr2::kord::ReceiverInterface::EJointValue::S_SENSED_TRQ);

  for (size_t i = 0; i < KORD_JOINT_COUNT; ++i)
  {
    set_state(joint_position_itfs_[i], position_states[i]);
    set_state(joint_velocity_itfs_[i], velocity_states[i]);
    set_state(joint_acceleration_itfs_[i], acceleration_states[i]);
    set_state(joint_effort_itfs_[i], torque_states[i]);

    set_command(joint_position_itfs_[i], position_states[i]);
    set_command(joint_velocity_itfs_[i], velocity_states[i]);
    // The robot can report NaN accelerations. KORD CBun 3.1.0 does not follow such commands.
    set_command(joint_acceleration_itfs_[i], 0.0);
  }

  // The first digital output commands keep the current state of the outputs.
  const auto digital_output = static_cast<uint64_t>(rcv_iface_->getDigitalOutput());
  digital_output_service_.reset();
  for (size_t i = 0; i < KORD_OUTPUT_COUNT; ++i)
  {
    if (!digital_outputs_itfs_[i].empty())
    {
      const double value = bit_helpers::bit_to_double(bit_helpers::is_set(digital_output, i));
      set_state(digital_outputs_itfs_[i], value);
      set_command(digital_outputs_itfs_[i], value);
    }
  }
  output_commands_handled_ = get_digital_output_commands();
  RCLCPP_INFO_EXPRESSION(
    get_logger(), logging_verbose_, "Initial digital output state: 0x%016lX", digital_output);

  skip_jcontrol_ = false;
  if (ros_services_)
  {
    ros_services_->resume();
  }

  RCLCPP_INFO(get_logger(), "Successfully activated!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

// Logs the status flags. With only_on_change, it logs only after a change.
void KassowKordHardwareInterface::log_flags(const char * event, bool only_on_change)
{
  const RobotFlags flags = read_robot_flags();
  const std::array<unsigned int, 5> values = {
    flags.motion, flags.safety, flags.button, flags.hw, flags.alarm};
  if (only_on_change && values == flags_logged_)
  {
    return;
  }
  flags_logged_ = values;
  RCLCPP_INFO_EXPRESSION(
    get_logger(), logging_verbose_, "%s. %s", event, flags.to_string().c_str());
}

// Reads the flags and copies them to the state of the ROS services.
RobotFlags KassowKordHardwareInterface::read_robot_flags()
{
  const RobotFlags flags{
    rcv_iface_->getMotionFlags(), rcv_iface_->getRobotSafetyFlags(), rcv_iface_->getButtonFlags(),
    rcv_iface_->getHWFlags(), rcv_iface_->systemAlarmState()};

  if (ros_services_)
  {
    ros_services_->robot_state().motion_flags.store(flags.motion, std::memory_order_relaxed);
    ros_services_->robot_state().safety_flags.store(flags.safety, std::memory_order_relaxed);
    ros_services_->robot_state().button_flags.store(flags.button, std::memory_order_relaxed);
    ros_services_->robot_state().hw_flags.store(flags.hw, std::memory_order_relaxed);
    ros_services_->robot_state().alarm_state.store(flags.alarm, std::memory_order_relaxed);
  }
  return flags;
}

hardware_interface::CallbackReturn KassowKordHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (ros_services_)
  {
    ros_services_->pause();
  }
  digital_output_service_.abort();
  digital_output_service_.reset();

  RCLCPP_INFO(get_logger(), "Successfully deactivated!");
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type KassowKordHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!kord_->waitSync(std::chrono::milliseconds(waitSync_timeout_ms)))
  {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Kord waitSync timeout");
    return hardware_interface::return_type::ERROR;
  }

  rcv_iface_->fetchData();

  log_flags("Flags changed", true);

  position_states = rcv_iface_->getJoint(kr2::kord::ReceiverInterface::EJointValue::S_ACTUAL_Q);
  velocity_states = rcv_iface_->getJoint(kr2::kord::ReceiverInterface::EJointValue::S_ACTUAL_QD);
  acceleration_states =
    rcv_iface_->getJoint(kr2::kord::ReceiverInterface::EJointValue::S_ACTUAL_QDD);
  torque_states = rcv_iface_->getJoint(kr2::kord::ReceiverInterface::EJointValue::S_SENSED_TRQ);

  for (size_t i = 0; i < KORD_JOINT_COUNT; ++i)
  {
    set_state(joint_position_itfs_[i], position_states[i]);
    set_state(joint_velocity_itfs_[i], velocity_states[i]);
    set_state(joint_acceleration_itfs_[i], acceleration_states[i]);
    set_state(joint_effort_itfs_[i], torque_states[i]);
  }

  if (has_tcp_pose_)
  {
    const auto tcp_pose = rcv_iface_->getTCPWithQuaternion();
    for (size_t i = 0; i < KORD_TCP_POSE_SIZE; ++i)
    {
      set_state(tcp_pose_itfs_[i], tcp_pose[i]);
    }
  }

  read_digital_io();
  update_digital_output_request();

  if (rcv_iface_->systemAlarmState())
  {
    // write() deactivates the hardware when the robot does not accept commands.
    return hardware_interface::return_type::OK;
  }

  process_ros_services();
  return hardware_interface::return_type::OK;
}

void KassowKordHardwareInterface::read_digital_io()
{
  const auto digital_input = static_cast<uint64_t>(rcv_iface_->getDigitalInput());
  for (size_t i = 0; i < KORD_INPUT_COUNT; ++i)
  {
    if (!digital_inputs_itfs_[i].empty())
    {
      set_state(
        digital_inputs_itfs_[i], bit_helpers::bit_to_double(bit_helpers::is_set(digital_input, i)));
    }
  }

  const auto digital_output = static_cast<uint64_t>(rcv_iface_->getDigitalOutput());
  for (size_t i = 0; i < KORD_OUTPUT_COUNT; ++i)
  {
    if (!digital_outputs_itfs_[i].empty())
    {
      set_state(
        digital_outputs_itfs_[i],
        bit_helpers::bit_to_double(bit_helpers::is_set(digital_output, i)));
    }
  }
}

// IO request: monitored with the output state. directJControl is not paused.
void KassowKordHardwareInterface::update_digital_output_request()
{
  if (digital_output_service_.get_state() == KordServiceState::DISPATCHED)
  {
    digital_output_service_.poll(*rcv_iface_);
  }
  if (!digital_output_service_.is_finished())
  {
    return;
  }

  const auto state = digital_output_service_.get_state();
  if (state != KordServiceState::SUCCESS)
  {
    // Do not send the request again. The next request needs new commands.
    output_commands_handled_ = output_commands_requested_;

    const uint64_t unchanged = digital_output_service_.get_unchanged_bits(
      static_cast<uint64_t>(rcv_iface_->getDigitalOutput()));
    outputs_unchanged_.clear();
    for (size_t i = 0; i < KORD_OUTPUT_COUNT; ++i)
    {
      if (bit_helpers::is_set(unchanged, i))
      {
        outputs_unchanged_ += ' ';
        outputs_unchanged_ += digital_outputs_itfs_[i];
      }
    }
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 500, "Digital output request %s. Outputs that did not change:%s",
      state == KordServiceState::TIMEOUT ? "timed out" : "failed", outputs_unchanged_.c_str());
  }
  digital_output_service_.reset();
}

void KassowKordHardwareInterface::process_ros_services()
{
  skip_jcontrol_ = false;
  if (!ros_services_)
  {
    return;
  }

  // GetPayload: read from memory, updated by fetchData() in this cycle.
  ros_services_->get_payload().serve(*rcv_iface_);

  // SetLoad: monitored with the command token. directJControl is paused until it finishes.
  auto & set_load = ros_services_->set_load();
  const auto state = set_load.get_state();
  if (state == KordServiceState::REQUESTED)
  {
    const unsigned int flags = rcv_iface_->getMotionFlags();
    const bool is_standby = (flags & EMotionFlags::MOTION_FLAG_STANDBY) != 0;
    const bool is_init = (flags & EMotionFlags::MOTION_FLAG_INIT) != 0;
    const double max_v = get_max_joint_velocity();
    const double VELOCITY_THRESHOLD = 1e-4;

    if (max_v > VELOCITY_THRESHOLD)
    {
      RCLCPP_WARN(get_logger(), "SetLoad: robot is moving (max_vel: %e). Rejecting.", max_v);
      set_load.abort();
    }
    else if (is_standby || is_init)
    {
      skip_jcontrol_ = true;
      RCLCPP_INFO(
        get_logger(), "SetLoad: dispatching. Motion flags: [%s]",
        motion_flags_to_string(flags).c_str());
      set_load.dispatch(*ctl_iface_);
    }
    else
    {
      skip_jcontrol_ = true;
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 500, "SetLoad: waiting for STANDBY. Motion flags: [%s]",
        motion_flags_to_string(flags).c_str());
    }
  }
  else if (state == KordServiceState::DISPATCHED)
  {
    skip_jcontrol_ = true;
    set_load.poll(*rcv_iface_);
  }
}

hardware_interface::return_type KassowKordHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!deactivate_latched_)
  {
    const RobotFlags flags = read_robot_flags();
    if (!flags.commands_allowed())
    {
      RCLCPP_ERROR(get_logger(), "Deactivating. %s", flags.to_string().c_str());
      deactivate_latched_ = true;
    }
  }
  if (deactivate_latched_)
  {
    return hardware_interface::return_type::DEACTIVATE;
  }

  for (size_t i = 0; i < KORD_JOINT_COUNT; ++i)
  {
    position_cmds[i] = get_command(joint_position_itfs_[i]);
    velocity_cmds[i] = get_command(joint_velocity_itfs_[i]);
    acceleration_cmds[i] = get_command(joint_acceleration_itfs_[i]);
  }

  if (skip_jcontrol_)
  {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 500, "SetLoad in progress: skipping directJControl.");
  }
  else if (!ctl_iface_->directJControl(position_cmds, velocity_cmds, acceleration_cmds))
  {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Kord failed to write joint positions");
    return hardware_interface::return_type::ERROR;
  }

  write_digital_outputs();
  return hardware_interface::return_type::OK;
}

DigitalOutputCommands KassowKordHardwareInterface::get_digital_output_commands() const
{
  DigitalOutputCommands commands;
  for (size_t i = 0; i < KORD_OUTPUT_COUNT; ++i)
  {
    if (digital_outputs_itfs_[i].empty())
    {
      continue;
    }
    const double cmd = get_command(digital_outputs_itfs_[i]);
    if (std::isnan(cmd))
    {
      continue;  // no command: keep the output as it is
    }
    commands.mask = bit_helpers::set(commands.mask, i);
    if (bit_helpers::double_to_bit(cmd))
    {
      commands.values = bit_helpers::set(commands.values, i);
    }
  }
  return commands;
}

void KassowKordHardwareInterface::write_digital_outputs()
{
  if (digital_output_service_.get_state() != KordServiceState::IDLE)
  {
    return;
  }

  const DigitalOutputCommands commands = get_digital_output_commands();
  if (commands == output_commands_handled_)
  {
    return;
  }

  const auto outputs = static_cast<uint64_t>(rcv_iface_->getDigitalOutput());
  const uint64_t disable_mask =
    bit_helpers::get_bits_to_disable(commands.values, outputs) & commands.mask;
  const uint64_t enable_mask =
    bit_helpers::get_bits_to_enable(commands.values, outputs) & commands.mask;
  if (!enable_mask && !disable_mask)
  {
    output_commands_handled_ = commands;
    return;
  }

  // Break-before-make: enable only after the outputs show the disabled bits.
  const bool enable = disable_mask == 0;
  output_commands_requested_ = commands;
  output_commands_handled_ = {};  // the outputs change: compare them again after this request
  digital_output_service_.request(
    enable ? enable_mask : disable_mask, enable, io_request_timeout_ticks_);
  digital_output_service_.dispatch(*ctl_iface_);
  RCLCPP_DEBUG(
    get_logger(), "Digital output request %ld sent: %s 0x%016lX",
    digital_output_service_.get_request_rid(), enable ? "enable" : "disable",
    enable ? enable_mask : disable_mask);
}

namespace
{
struct KordRequest
{
  kr2::kord::ControlInterface::EClearRequest id;
  const char * name;
};

KordRequest to_kord_request(ClearRequest request)
{
  using Kord = kr2::kord::ControlInterface;
  switch (request)
  {
    case ClearRequest::CLEAR_HALT:
      return {Kord::EClearRequest::CLEAR_HALT, "CLEAR_HALT"};
    case ClearRequest::UNSUSPEND:
      return {Kord::EClearRequest::UNSUSPEND, "UNSUSPEND"};
    case ClearRequest::CBUN_EVENT:
      return {Kord::EClearRequest::CBUN_EVENT, "CBUN_EVENT"};
    case ClearRequest::CONTINUE_INIT:
      return {Kord::EClearRequest::CONTINUE_INIT, "CONTINUE_INIT"};
  }
  return {Kord::EClearRequest::CLEAR_HALT, "UNKNOWN"};
}
}  // namespace

/// BEGIN 3.0.1 to 3.0.6 SUPPORT ///
// Moves the interfaces of TB_1 - TB_4 to the bits 16-19, where a CBun older than 3.1.0 reports
// them, and removes the outputs that it does not have.
void KassowKordHardwareInterface::set_use_cbun_3_0(bool use)
{
  if (use_cbun_3_0_)
  {
    digital_outputs_itfs_ = digital_outputs_itfs_3_1_;
  }
  use_cbun_3_0_ = use;
  digital_output_service_.set_use_cbun_3_0(use);
  if (!use)
  {
    return;
  }

  digital_outputs_itfs_3_1_ = digital_outputs_itfs_;
  for (size_t i = 12; i < KORD_OUTPUT_COUNT; ++i)
  {
    digital_outputs_itfs_[i].clear();
    if (i >= 16 && !digital_outputs_itfs_3_1_[i].empty())
    {
      set_state(digital_outputs_itfs_3_1_[i], 0.0);
    }
  }
  for (size_t i = 12; i < 16; ++i)
  {
    digital_outputs_itfs_[i + 4] = digital_outputs_itfs_3_1_[i];
  }
}

/// END 3.0.1 to 3.0.6 SUPPORT ///
void KassowKordHardwareInterface::check_kord_versions()
{
  constexpr auto RESPONSE_TIMEOUT = std::chrono::seconds(2);
  /// BEGIN 3.0.1 to 3.0.6 SUPPORT ///
  set_use_cbun_3_0(false);
  /// END 3.0.1 to 3.0.6 SUPPORT ///

  try
  {
    const auto token = ctl_iface_->transmitRequest(kr2::kord::RequestSystem().asGetVersion());
    const auto deadline = std::chrono::steady_clock::now() + RESPONSE_TIMEOUT;
    while (!rcv_iface_->hasResponse(token))
    {
      if (
        std::chrono::steady_clock::now() > deadline ||
        !kord_->waitSync(std::chrono::milliseconds(100)))
      {
        RCLCPP_WARN(get_logger(), "The robot did not send the KORD CBun version.");
        return;
      }
      rcv_iface_->fetchData();
    }

    using kr2::kord::protocol::GetVersionResponse;
    const auto response = rcv_iface_->getResponse<GetVersionResponse>(token);
    const std::string cbun_version =
      response.getVersionInfo(GetVersionResponse::VersionType::KORD_CBUN).version;
    RCLCPP_INFO(
      get_logger(), "KORD CBun version: %s, kord-api version: %s", cbun_version.c_str(),
      API_VERSION);

    if (const auto warning = version_warning(cbun_version, API_VERSION); !warning.empty())
    {
      RCLCPP_WARN(get_logger(), "%s", warning.c_str());
    }
    /// BEGIN 3.0.1 to 3.0.6 SUPPORT ///
    const auto version = parse_version(cbun_version);
    if (version && *version < std::array<unsigned int, 3>{3, 1, 0})
    {
      RCLCPP_WARN(
        get_logger(),
        "The KORD CBun %s is supported with limits: TB_5 - TB_8, DO_9 - DO_16 and DI_17 - DI_32 "
        "are not available. They read 0 and commands to them are ignored.",
        cbun_version.c_str());
      set_use_cbun_3_0(true);
    }
    /// END 3.0.1 to 3.0.6 SUPPORT ///
  }
  catch (const std::exception & e)
  {
    RCLCPP_WARN(get_logger(), "Cannot read the KORD CBun version: %s", e.what());
  }
}

// Sends the clear requests that the robot needs, one at a time, until it accepts commands.
// Returns false only if the synchronization with KORD fails. The caller checks the flags.
bool KassowKordHardwareInterface::clean_alarms()
{
  // The robot can need one request for each state: halt, suspend, CBun event and initialization.
  constexpr size_t MAX_REQUESTS = 4;
  constexpr auto REACTION_TIMEOUT = std::chrono::seconds(2);

  rcv_iface_->fetchData();
  const auto wait_for_data = [this]()
  {
    if (!kord_->waitSync(std::chrono::milliseconds(10), kr2::kord::F_SYNC_FULL_ROTATION))
    {
      RCLCPP_ERROR(get_logger(), "Sync wait timed out, exiting.");
      return false;
    }
    rcv_iface_->fetchData();
    return true;
  };

  for (size_t i = 0; i < MAX_REQUESTS; ++i)
  {
    const RobotFlags flags = read_robot_flags();
    const auto request = flags.clear_request();
    if (flags.commands_allowed() || !request)
    {
      return true;
    }

    const auto [kord_request, name] = to_kord_request(*request);
    RCLCPP_INFO_EXPRESSION(
      get_logger(), logging_verbose_, "Sending %s. %s", name, flags.to_string().c_str());
    const int64_t token = ctl_iface_->clearAlarmRequest(kord_request);

    // Wait for the answer of KORD. The status says if KORD received the request.
    // It does not say if the state of the robot changed.
    while (rcv_iface_->getCommandStatus(token) == -1)
    {
      if (!wait_for_data())
      {
        return false;
      }
    }
    // kord-api 3.0.2 ECommandStatusFlags, by value.
    constexpr const char * STATUS_NAMES[] = {"ACCEPTED",     "CBUN_ERROR",       "RC_API_ERROR",
                                             "CRC_MISMATCH", "COMMANDS_OVERLAP", "LOST"};
    const auto status = rcv_iface_->getCommandStatus(token);
    RCLCPP_INFO_EXPRESSION(
      get_logger(), logging_verbose_, "%s command status: %s (%d)", name,
      status >= 0 && status < static_cast<int>(std::size(STATUS_NAMES)) ? STATUS_NAMES[status]
                                                                        : "UNKNOWN",
      static_cast<int>(status));

    // Wait until the robot accepts commands or needs a different request. A hidden event can
    // appear after the state change, so an empty request does not end the wait.
    const auto deadline = std::chrono::steady_clock::now() + REACTION_TIMEOUT;
    while (true)
    {
      const RobotFlags current = read_robot_flags();
      const auto next = current.clear_request();
      if (current.commands_allowed() || (next && next != request))
      {
        break;
      }
      if (std::chrono::steady_clock::now() > deadline)
      {
        RCLCPP_WARN(get_logger(), "%s did not change the state of the robot in time.", name);
        return true;
      }
      if (!wait_for_data())
      {
        return false;
      }
    }
  }
  return true;
}

}  // namespace kassow_kord_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  kassow_kord_hardware_interface::KassowKordHardwareInterface, hardware_interface::SystemInterface)
