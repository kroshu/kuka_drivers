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

#ifndef KUKA_EKI_RSI_DRIVER__HARDWARE_INTERFACE_EKI_RSI_HPP_
#define KUKA_EKI_RSI_DRIVER__HARDWARE_INTERFACE_EKI_RSI_HPP_

#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include "kuka_rsi_driver/hardware_interface_rsi_base.hpp"

namespace kuka_eki_rsi_driver
{
class KukaEkiRsiHardwareInterface : public kuka_rsi_driver::KukaRSIHardwareInterfaceBase
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(KukaEkiRsiHardwareInterface)

  KukaEkiRsiHardwareInterface() : KukaRSIHardwareInterfaceBase("KukaEkiRsiHardwareInterface") {}

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_command_interface_descriptions() override;

  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_state_interface_descriptions() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;

  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

  void eki_init(const kuka::external::control::kss::InitializationData &);

private:
  void Read(const int64_t request_timeout) override;

  void CreateRobotInstance(const kuka::external::control::kss::Configuration &) override;

  InitSequenceReport init_report_;
  std::mutex init_mtx_;
  std::condition_variable init_cv_;

  bool rsi_stop_requested_ = false;
  bool verify_robot_model_;
};
}  // namespace kuka_eki_rsi_driver

#endif  // KUKA_EKI_RSI_DRIVER__HARDWARE_INTERFACE_EKI_RSI_HPP_
