// Copyright 2025 KUKA Hungaria Kft.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <cctype>
#include <chrono>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "kuka_drivers_core/hardware_interface_types.hpp"
#include "kuka_eki_rsi_driver/hardware_interface_eki_rsi.hpp"
#include "kuka_rsi_driver/rsi_event_observers.hpp"

#include "kuka/external-control-sdk/kss/eki/initialization_data.h"
#include "kuka/external-control-sdk/kss/eki/robot_interface.h"

namespace kuka_eki_rsi_driver
{
namespace
{
using kuka::external::control::kss::InitializationData;

class EkiEventHandlerExtension : public kuka::external::control::kss::IEventHandlerExtension
{
public:
  explicit EkiEventHandlerExtension(KukaEkiRsiHardwareInterface * hw_interface)
  : logger_(rclcpp::get_logger("KukaEkiRsiHardwareInterface")), hw_interface_(hw_interface)
  {
  }

  void OnConnected(const InitializationData & init_data) override
  {
    hw_interface_->set_server_event(kuka_drivers_core::HardwareEvent::COMMAND_ACCEPTED);
    RCLCPP_INFO(logger_, "Client successfully established a connection to the EKI server");
    hw_interface_->eki_init(init_data);
  }

private:
  const rclcpp::Logger logger_;
  KukaEkiRsiHardwareInterface * hw_interface_;
};
}  // namespace

CallbackReturn KukaEkiRsiHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (KukaRSIHardwareInterfaceBase::on_init(params) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_, "Controller IP: %s", info_.hardware_parameters.at("controller_ip").c_str());

  auto it = info_.hardware_parameters.find("verify_robot_model");
  verify_robot_model_ = (it != info_.hardware_parameters.end() && it->second == "True");
  RCLCPP_INFO(
    logger_, "Robot model verification: %s", verify_robot_model_ ? "enabled" : "disabled");

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::InterfaceDescription>
KukaEkiRsiHardwareInterface::export_unlisted_command_interface_descriptions()
{
  auto command_interfaces =
    KukaRSIHardwareInterfaceBase::export_unlisted_command_interface_descriptions();
  for (const auto & name : {hardware_interface::CONTROL_MODE, hardware_interface::CYCLE_TIME})
  {
    hardware_interface::InterfaceInfo info;
    info.name = name;
    info.data_type = "double";
    info.initial_value = "0";
    command_interfaces.emplace_back(interface_prefix_ + hardware_interface::CONFIG_PREFIX, info);
  }
  return command_interfaces;
}

std::vector<hardware_interface::InterfaceDescription>
KukaEkiRsiHardwareInterface::export_unlisted_state_interface_descriptions()
{
  auto state_interfaces =
    KukaRSIHardwareInterfaceBase::export_unlisted_state_interface_descriptions();

  control_state_.status_manager.RegisterStateInterfaces(state_interfaces, interface_prefix_);

  return state_interfaces;
}

CallbackReturn KukaEkiRsiHardwareInterface::on_configure(const rclcpp_lifecycle::State &)
{
  rsi_stop_requested_ = false;
  {
    std::lock_guard<std::mutex> lk{init_mtx_};
    init_report_ = {};
  }

  kuka::external::control::kss::Configuration eki_config;
  eki_config.installed_interface =
    kuka::external::control::kss::Configuration::InstalledInterface::EKI_RSI;
  eki_config.kli_ip_address = info_.hardware_parameters.at("controller_ip");
  eki_config.client_ip = info_.hardware_parameters.at("client_ip");
  eki_config.client_port = std::stoi(info_.hardware_parameters.at("client_port"));

  if (!SetupRobot(
        eki_config, std::make_unique<kuka_rsi_driver::EventObserver>(this),
        std::make_unique<EkiEventHandlerExtension>(this)))
  {
    return CallbackReturn::ERROR;
  }

  auto status = robot_ptr_->RegisterStatusResponseHandler(
    std::make_unique<kuka_rsi_driver::StatusUpdateHandler>(this, &control_state_.status_manager));
  if (status.return_code != kuka::external::control::ReturnCode::OK)
  {
    RCLCPP_ERROR(logger_, "Registering status response handler failed: %s", status.message);
    robot_ptr_.reset();
    return CallbackReturn::ERROR;
  }

  // Wait for the response to arrive from the controller
  InitSequenceReport init_report;
  bool initialization_timed_out = false;
  {
    std::unique_lock<std::mutex> lk{init_mtx_};
    initialization_timed_out = !init_cv_.wait_for(
      lk, std::chrono::seconds(1), [this] { return init_report_.sequence_complete; });
    init_report = init_report_;
  }

  if (initialization_timed_out)
  {
    RCLCPP_ERROR(
      logger_, "Timed out waiting for initialization data from the EKI server at %s",
      eki_config.kli_ip_address.c_str());
    robot_ptr_.reset();
    return CallbackReturn::ERROR;
  }

  if (verify_robot_model_)
  {
    if (!init_report.ok)
    {
      RCLCPP_ERROR(
        logger_, "The driver is incompatible with the current hardware and software setup: %s",
        init_report.reason.c_str());
      robot_ptr_.reset();
      return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(logger_, "The driver is compatible with the current hardware and software setup");
  }
  else
  {
    RCLCPP_INFO(logger_, "Robot model verification is disabled, proceeding with the connection.");
  }

  RCLCPP_INFO(
    logger_, "Network setup successful - Controller: %s, RSI listening on %s:%d",
    eki_config.kli_ip_address.c_str(), eki_config.client_ip.c_str(), eki_config.client_port);

  return CallbackReturn::SUCCESS;
}

CallbackReturn KukaEkiRsiHardwareInterface::on_activate(const rclcpp_lifecycle::State & state)
{
  rsi_stop_requested_ = false;
  const auto status =
    robot_ptr_->PrepareRsiSession(std::chrono::steady_clock::now() + INIT_WAIT_DURATION);
  if (status.return_code != kuka::external::control::ReturnCode::OK)
  {
    RCLCPP_ERROR(logger_, "Preparing RSI session failed: %s", status.message);
    return CallbackReturn::FAILURE;
  }

  try
  {
    return KukaRSIHardwareInterfaceBase::extended_activation(state);
  }
  catch (const std::runtime_error & error)
  {
    runtime_state_.msg_received = false;
    rsi_stop_requested_ = true;
    set_server_event(kuka_drivers_core::HardwareEvent::ERROR);
    RCLCPP_ERROR(logger_, "Sending initial RSI control signal failed: %s", error.what());
    return CallbackReturn::FAILURE;
  }
}

CallbackReturn KukaEkiRsiHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & state)
{
  return KukaRSIHardwareInterfaceBase::extended_deactivation(state);
}

hardware_interface::return_type KukaEkiRsiHardwareInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & duration)
{
  control_state_.status_manager.UpdateStateInterfaces(
    *this, unlisted_state_interfaces_, interface_prefix_);

  const auto result = KukaRSIHardwareInterfaceBase::read(time, duration);
  if (!runtime_state_.is_active)
  {
    // TODO(Svastits): remove this for lyrical, where controller_manager log spamming is fixed
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return result;
}

hardware_interface::return_type KukaEkiRsiHardwareInterface::write(
  const rclcpp::Time & time, const rclcpp::Duration & duration)
{
  if (rsi_stop_requested_)
  {
    return hardware_interface::return_type::DEACTIVATE;
  }

  try
  {
    return KukaRSIHardwareInterfaceBase::write(time, duration);
  }
  catch (const std::runtime_error & error)
  {
    runtime_state_.msg_received = false;
    rsi_stop_requested_ = true;
    set_server_event(kuka_drivers_core::HardwareEvent::ERROR);
    RCLCPP_ERROR(logger_, "Sending RSI control signal failed: %s", error.what());
    return hardware_interface::return_type::DEACTIVATE;
  }
}

std::tuple<std::size_t, std::size_t, std::string> GetPayloadReachAndType(
  const std::string & input, const char * regex)
{
  std::regex pattern(regex, std::regex_constants::ECMAScript | std::regex_constants::icase);
  std::smatch match;

  if (std::regex_search(input.cbegin(), input.cend(), match, pattern))
  {
    const std::size_t payload = std::stoull(match[1].str());
    const std::size_t reach = std::stoull(match[2].str());
    const std::string type = match[3].str();
    return {payload, reach, type};
  }

  return {0, 0, ""};
}

std::tuple<std::size_t, std::size_t, std::string> ProcessKrcReportedRobotName(
  const std::string & input)
{
  std::string trimmed = input.substr(1);
  std::size_t space_pos = trimmed.find(' ');
  std::string robot_model = trimmed.substr(0, space_pos);
  std::transform(robot_model.begin(), robot_model.end(), robot_model.begin(), ::tolower);
  return GetPayloadReachAndType(robot_model, "kr(\\d+)r(\\d+)_*([a-z\\d]*)");
}

void KukaEkiRsiHardwareInterface::eki_init(const InitializationData & init_data)
{
  {
    std::lock_guard<std::mutex> lk{init_mtx_};
    const auto [p_exp, r_exp, t_exp] =
      GetPayloadReachAndType(info_.hardware_parameters.at("name"), "kr(\\d+)_r(\\d+)_*([a-z\\d]*)");

    const auto * eki_init_data =
      dynamic_cast<const kuka::external::control::kss::eki::EKIInitializationData *>(&init_data);
    if (!eki_init_data)
    {
      init_report_ = {true, false, "Unexpected initialization data type for EKI"};
      init_cv_.notify_one();
      return;
    }

    const auto [p_rep, r_rep, t_rep] = ProcessKrcReportedRobotName(eki_init_data->model_name);
    if (p_exp != p_rep || r_exp != r_rep || t_exp != t_rep)
    {
      std::ostringstream oss;
      oss << "Robot model mismatch detected: expected model with payload of " << p_exp
          << ", reach of " << r_exp << ", and type of '" << t_exp
          << "', but found one with payload of " << p_rep << ", reach of " << r_rep
          << "and type of '" << t_rep << "'";
      init_report_ = {true, false, oss.str()};
    }
    else if (info_.joints.size() != init_data.GetTotalAxisCount())
    {
      std::ostringstream oss;
      oss << "Mismatch in axis count: Driver expects " << info_.joints.size()
          << ", but EKI server reported " << init_data.GetTotalAxisCount();
      init_report_ = {true, false, oss.str()};
    }
    else
    {
      init_report_ = {true, true, ""};
    }
  }
  init_cv_.notify_one();
}

void KukaEkiRsiHardwareInterface::Read(const int64_t request_timeout)
{
  if (rsi_stop_requested_)
  {
    return;
  }

  if (control_state_.status_manager.IsEmergencyStopActive())
  {
    RCLCPP_ERROR(logger_, "Emergency stop detected!");
    set_server_event(kuka_drivers_core::HardwareEvent::ERROR);
  }
  else if (!control_state_.status_manager.DrivesPowered())
  {
    RCLCPP_ERROR(logger_, "Drives are not powered!");
    set_server_event(kuka_drivers_core::HardwareEvent::ERROR);
  }

  KukaRSIHardwareInterfaceBase::Read(request_timeout);
  if (!runtime_state_.msg_received)
  {
    rsi_stop_requested_ = true;
    set_server_event(kuka_drivers_core::HardwareEvent::ERROR);
  }
}

void KukaEkiRsiHardwareInterface::CreateRobotInstance(
  const kuka::external::control::kss::Configuration & config)
{
  robot_ptr_ = std::make_unique<kuka::external::control::kss::eki::Robot>(config);
}
}  // namespace kuka_eki_rsi_driver

PLUGINLIB_EXPORT_CLASS(
  kuka_eki_rsi_driver::KukaEkiRsiHardwareInterface, hardware_interface::SystemInterface)
