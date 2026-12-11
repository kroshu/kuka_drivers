// Copyright 2026 KUKA Hungaria Kft.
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

#include <netinet/in.h>
#include <sys/socket.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "gtest/gtest.h"
#include "hardware_interface/hardware_component.hpp"
#include "kuka/external-control-sdk/kss/eki/robot_interface.h"
#include "kuka/external-control-sdk/utils/os-core-udp-communication/socket.h"
#include "kuka_eki_rsi_driver/hardware_interface_eki_rsi.hpp"
#include "lifecycle_msgs/msg/state.hpp"

namespace
{
namespace kss = kuka::external::control::kss;
using kuka::external::control::ReturnCode;
using kuka::external::control::Status;

int GetEphemeralUdpPort()
{
  os::core::udp::communication::Socket socket;
  if (
    socket.Map() < 0 ||
    socket.Bind(os::core::udp::communication::SocketAddress("127.0.0.1", 0)) < 0)
  {
    return 0;
  }
  sockaddr_in address{};
  socklen_t address_length = sizeof(address);
  if (
    getsockname(socket.GetSocketFd(), reinterpret_cast<sockaddr *>(&address), &address_length) < 0)
  {
    return 0;
  }
  return ntohs(address.sin_port);
}

struct LinkState
{
  ReturnCode receive_result = ReturnCode::OK;
  ReturnCode send_result = ReturnCode::OK;
  int receives = 0;
  int sends = 0;
  int starts = 0;
  bool pending_request_at_start = true;
  bool initial_positions_set_at_start = true;
};

class FakeRobot : public kss::eki::Robot
{
public:
  explicit FakeRobot(std::shared_ptr<LinkState> link)
  : Robot(CreateConfiguration()), link_(std::move(link))
  {
  }

  Status Setup() override { return {ReturnCode::OK}; }
  Status StartControlling(kuka::external::control::ControlMode) override
  {
    ++link_->starts;
    link_->pending_request_at_start =
      endpoint_.IsRequestActive() || endpoint_.ReceiveOrTimeout(std::chrono::milliseconds(1));
    link_->initial_positions_set_at_start = control_signal_.InitialPositionsSet();
    return {ReturnCode::OK};
  }
  bool SetupEndpoint(int port) { return endpoint_.Setup("127.0.0.1", port); }
  bool ReceivePendingRequest()
  {
    return endpoint_.ReceiveOrTimeout(std::chrono::milliseconds(100));
  }
  void SetInitialPositions() { control_signal_.SetInitialPositions(initial_motion_state_); }
  Status SetCycleTime(kss::CycleTime) override { return {ReturnCode::OK}; }
  Status CancelRsiProgram() override { return {ReturnCode::OK}; }
  Status StartMonitoring() override { return {ReturnCode::OK}; }
  Status CreateMonitoringSubscription(
    std::function<void(kuka::external::control::BaseMotionState &)>) override
  {
    return {ReturnCode::OK};
  }
  Status CancelMonitoringSubscription() override { return {ReturnCode::OK}; }
  bool HasMonitoringSubscription() override { return false; }
  Status StopControlling() override { return {ReturnCode::OK}; }
  Status StopMonitoring() override { return {ReturnCode::OK}; }
  Status SendControlSignal() override
  {
    ++link_->sends;
    return {link_->send_result, "injected send result"};
  }
  Status ReceiveMotionState(std::chrono::milliseconds) override
  {
    ++link_->receives;
    return {link_->receive_result, "injected receive result"};
  }
  kuka::external::control::BaseControlSignal & GetControlSignal() override
  {
    return Robot::GetControlSignal();
  }
  Status ResetControlSignal() override { return {ReturnCode::OK}; }
  kuka::external::control::BaseMotionState & GetLastMotionState() override
  {
    return Robot::GetLastMotionState();
  }
  Status SwitchControlMode(kuka::external::control::ControlMode) override
  {
    return {ReturnCode::OK};
  }
  Status RegisterEventHandler(std::unique_ptr<kuka::external::control::EventHandler> &&) override
  {
    return {ReturnCode::OK};
  }

private:
  static kss::Configuration CreateConfiguration()
  {
    kss::Configuration config;
    for (std::size_t i = 0; i < config.dof; ++i)
    {
      config.joint_configs.emplace_back(
        "joint" + std::to_string(i + 1), kss::JointConfiguration::Type::REVOLUTE, false);
    }
    return config;
  }

  std::shared_ptr<LinkState> link_;
};

class TestableEkiHardware : public kuka_eki_rsi_driver::KukaEkiRsiHardwareInterface
{
public:
  void SetRobot(std::shared_ptr<LinkState> link)
  {
    auto fake_robot = std::make_unique<FakeRobot>(std::move(link));
    robot = fake_robot.get();
    robot_ptr_ = std::move(fake_robot);
  }

  void SetActive(bool active) { runtime_state_.is_active = active; }
  void SetMessageReceived(bool received) { runtime_state_.msg_received = received; }
  void SetReadyStatus(bool drives_powered = true)
  {
    kss::StatusUpdate status;
    status.Reset();
    status.control_mode_ = kuka::external::control::ControlMode::JOINT_POSITION_CONTROL;
    status.cycle_time_ = kss::CycleTime::RSI_4MS;
    status.operation_mode_ = kuka::external::control::OperationMode::EXT;
    status.drives_powered_ = drives_powered;
    status.motion_possible_ = true;
    control_state_.status_manager.SetStatusInterfaces(status);
  }
  void ReadMotionState() { read(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.004)); }

  hardware_interface::return_type WriteControlSignal()
  {
    return write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.004));
  }

  FakeRobot * robot = nullptr;
};

class EkiRsiLinkFailure : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    auto implementation = std::make_unique<TestableEkiHardware>();
    hardware = implementation.get();
    component = std::make_unique<hardware_interface::HardwareComponent>(std::move(implementation));
    link = std::make_shared<LinkState>();

    hardware_interface::HardwareComponentParams params{};
    params.clock = std::make_shared<rclcpp::Clock>();
    params.hardware_info.name = "test_robot";
    params.hardware_info.type = "system";
    params.hardware_info.is_async = false;
    params.hardware_info.rw_rate = 250;
    params.hardware_info.hardware_parameters = {
      {"controller_ip", "127.0.0.1"}, {"client_ip", "127.0.0.1"}, {"client_port", "49152"}};
    hardware_interface::ComponentInfo gpio;
    gpio.name = "gpio";
    gpio.type = "gpio";
    params.hardware_info.gpios.push_back(gpio);

    ASSERT_EQ(
      component->initialize(params).id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    component->export_state_interfaces();
    component->export_command_interfaces();
    hardware->SetRobot(link);
  }

  TestableEkiHardware * hardware = nullptr;
  std::unique_ptr<hardware_interface::HardwareComponent> component;
  std::shared_ptr<LinkState> link;
};

// cppcheck-suppress syntaxError
TEST_F(EkiRsiLinkFailure, ReceiveFailureStopsFurtherReadsAndRequestsDeactivation)
{
  ASSERT_NE(hardware->robot, nullptr);
  hardware->SetActive(true);
  link->receive_result = ReturnCode::TIMEOUT;

  hardware->ReadMotionState();
  EXPECT_EQ(link->receives, 1);
  EXPECT_EQ(hardware->WriteControlSignal(), hardware_interface::return_type::DEACTIVATE);

  hardware->ReadMotionState();
  EXPECT_EQ(link->receives, 1);
}

// cppcheck-suppress syntaxError
TEST_F(EkiRsiLinkFailure, SendFailureRequestsDeactivationAndSuppressesFurtherSends)
{
  ASSERT_NE(hardware->robot, nullptr);
  hardware->SetActive(true);
  hardware->SetMessageReceived(true);
  link->send_result = ReturnCode::ERROR;

  EXPECT_EQ(hardware->WriteControlSignal(), hardware_interface::return_type::DEACTIVATE);
  EXPECT_EQ(link->sends, 1);
  EXPECT_EQ(hardware->WriteControlSignal(), hardware_interface::return_type::DEACTIVATE);
  EXPECT_EQ(link->sends, 1);
}

// cppcheck-suppress syntaxError
TEST_F(EkiRsiLinkFailure, ActivationDrainsPendingAndQueuedRequestsAndResetsControlSignal)
{
  const auto port = GetEphemeralUdpPort();
  ASSERT_GT(port, 0);
  ASSERT_TRUE(hardware->robot->SetupEndpoint(port));
  hardware->SetReadyStatus();
  hardware->initialize_command_interfaces(
    kuka_drivers_core::ControlMode::JOINT_POSITION_CONTROL, RsiCycleTime::RSI_4MS);
  os::core::udp::communication::Socket sender;
  ASSERT_GE(sender.Map(), 0);
  const os::core::udp::communication::SocketAddress address("127.0.0.1", port);
  const uint8_t stale_packet = 'x';

  for (int session = 0; session < 2; ++session)
  {
    SCOPED_TRACE(session);
    hardware->robot->SetInitialPositions();
    ASSERT_EQ(sender.SendTo(address, &stale_packet, sizeof(stale_packet)), 1);
    ASSERT_EQ(sender.SendTo(address, &stale_packet, sizeof(stale_packet)), 1);
    ASSERT_TRUE(hardware->robot->ReceivePendingRequest());
    ASSERT_EQ(hardware->on_activate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    EXPECT_EQ(link->starts, session + 1);
    EXPECT_FALSE(link->pending_request_at_start);
    EXPECT_FALSE(link->initial_positions_set_at_start);

    link->receive_result = ReturnCode::TIMEOUT;
    hardware->ReadMotionState();
    EXPECT_EQ(hardware->WriteControlSignal(), hardware_interface::return_type::DEACTIVATE);
    hardware->SetReadyStatus(false);
    ASSERT_EQ(hardware->on_deactivate(rclcpp_lifecycle::State{}), CallbackReturn::SUCCESS);
    link->receive_result = ReturnCode::OK;
    hardware->SetReadyStatus();
  }
}

// cppcheck-suppress syntaxError
TEST_F(EkiRsiLinkFailure, PreparationFailureDoesNotStartOrExchangeCyclicPackets)
{
  hardware->SetReadyStatus();
  EXPECT_EQ(hardware->on_activate(rclcpp_lifecycle::State{}), CallbackReturn::FAILURE);
  EXPECT_EQ(link->starts, 0);
  EXPECT_EQ(link->receives, 0);
  EXPECT_EQ(link->sends, 0);
}
}  // namespace
