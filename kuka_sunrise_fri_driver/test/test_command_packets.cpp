// Copyright 2026 Carroll Guertin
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

#include <gtest/gtest.h>

#include <algorithm>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "fri_client_sdk/HWIFClientApplication.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "kuka_drivers_core/control_mode.hpp"
#include "kuka_sunrise_fri_driver/hardware_interface.hpp"

using kuka_sunrise_fri_driver::KukaFRIHardwareInterface;
using Joints = std::vector<double>;

namespace
{
// Just enough protobuf for the FRI messages
std::string Varint(std::uint64_t value)
{
  std::string out;
  for (; value > 127; value >>= 7)
  {
    out += static_cast<char>((value & 127) | 128);
  }
  return out + static_cast<char>(value);
}
std::string Number(int tag, std::uint64_t value) { return Varint(tag << 3) + Varint(value); }
std::string Sub(int tag, const std::string & body)
{
  return Varint(tag << 3 | 2) + Varint(body.size()) + body;
}
std::string Double(int tag, double value)
{
  return Varint(tag << 3 | 1) + std::string(reinterpret_cast<char *>(&value), sizeof(value));
}
std::string JointValues(int tag, const Joints & values)
{
  std::string body;
  for (double value : values)
  {
    body += Double(1, value);
  }
  return Sub(tag, body);
}

// The robot's side of FRI: hands out one monitoring message per cycle and keeps what comes back
class PretendRobot : public KUKA::FRI::IConnection
{
public:
  bool open(int, const char *) override { return true; }
  void close() override {}
  bool isOpen() const override { return true; }

  int receive(char * buffer, int) override
  {
    const Joints zeros(7, 0.0);
    std::string drives;
    for (int i = 0; i < 7; ++i)
    {
      drives += Number(5, 2);
    }
    const std::string message =
      Sub(1, Number(1, 0x245142) + Number(2, ++sequence_) + Number(3, 0)) +
      Sub(2, Number(1, 7) + Number(2, 0) + drives + Number(6, 2) + Number(7, 0)) +
      Sub(
        3, JointValues(1, measured) + JointValues(2, zeros) + JointValues(3, interpolated) +
             JointValues(4, zeros) + JointValues(5, zeros)) +
      Sub(4, Number(1, state) + Number(2, 3) + Number(3, 5) + Number(4, multiplier)) +
      Sub(5, JointValues(1, interpolated) + Number(10, 1) + Number(11, 1) + Double(12, 1.0));
    std::memcpy(buffer, message.data(), message.size());
    return static_cast<int>(message.size());
  }

  bool send(const char * buffer, int size) override
  {
    // Joint positions are 7 doubles, each with its tag, in field 1 of command data (field 2)
    const std::string message(buffer, size), start = Varint(1 << 3 | 2) + Varint(63);
    const auto at = message.find(start + Varint(1 << 3 | 1));
    Joints position;
    for (int i = 0; at != std::string::npos && i < 7; ++i)
    {
      double value;
      std::memcpy(&value, message.data() + at + start.size() + i * 9 + 1, sizeof(value));
      position.push_back(value);
    }
    sent.push_back(position);
    return true;
  }

  KUKA::FRI::ESessionState state = KUKA::FRI::COMMANDING_WAIT;
  int multiplier = 1;
  Joints measured = Joints(7, 0.5);
  Joints interpolated = Joints(7, 0.5);
  std::vector<Joints> sent;  // an empty entry is a packet without joint positions

private:
  int sequence_ = 0;
};

std::vector<hardware_interface::InterfaceInfo> Interfaces(const std::vector<std::string> & names)
{
  std::vector<hardware_interface::InterfaceInfo> interfaces(names.size());
  for (std::size_t i = 0; i < names.size(); ++i)
  {
    interfaces[i].name = names[i];
  }
  return interfaces;
}

hardware_interface::HardwareInfo Description()
{
  hardware_interface::HardwareInfo info;
  info.name = "test";
  info.type = "system";
  info.hardware_parameters = {
    {"controller_ip", "127.0.0.1"}, {"client_ip", "127.0.0.1"}, {"client_port", "30200"}};
  info.joints.resize(7);
  for (int i = 0; i < 7; ++i)
  {
    info.joints[i].name = "joint_" + std::to_string(i + 1);
    info.joints[i].command_interfaces = Interfaces({"position", "stiffness", "damping", "effort"});
    info.joints[i].state_interfaces =
      Interfaces({"position", "effort", "external_torque", "commanded_position"});
  }
  info.gpios.resize(1);
  return info;
}

class CommandPacketsTest : public ::testing::TestWithParam<int>
{
protected:
  void SetUp() override
  {
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = Description();
    ASSERT_EQ(driver.on_init(params), hardware_interface::CallbackReturn::SUCCESS);
    client = std::make_unique<KUKA::FRI::HWIFClientApplication>(robot, driver);
    commands = driver.export_command_interfaces();
    Set(
      "control_mode", static_cast<double>(kuka_drivers_core::ControlMode::JOINT_POSITION_CONTROL));
  }

  void Set(const std::string & interface, double value)
  {
    for (auto & command : commands)
    {
      if (command.get_interface_name() == interface)
      {
        ASSERT_TRUE(command.set_value(value));
      }
    }
  }

  void Cycle(int cycles)
  {
    for (int i = 0; i < cycles; ++i)
    {
      ASSERT_TRUE(client->client_app_read());
      client->client_app_update();
      ASSERT_TRUE(client->client_app_write());
    }
  }

  // One session of the given number of cycles in each state, returns the packets of the active one
  std::vector<Joints> Session(int multiplier, int wait_cycles, int active_cycles, double target)
  {
    robot.multiplier = multiplier;
    Set("receive_multiplier", multiplier);
    robot.state = KUKA::FRI::COMMANDING_WAIT;
    Cycle(wait_cycles);
    robot.sent.clear();
    robot.state = KUKA::FRI::COMMANDING_ACTIVE;
    Set("position", target);
    Cycle(active_cycles);
    return robot.sent;
  }

  PretendRobot robot;
  KukaFRIHardwareInterface driver;
  std::unique_ptr<KUKA::FRI::HWIFClientApplication> client;
  std::vector<hardware_interface::CommandInterface> commands;
};
}  // namespace

TEST_P(CommandPacketsTest, EveryPacketCarriesTheCommandedPosition)
{
  // The number of cycles before control is active decides how the two sides start out
  for (int wait_cycles = 1; wait_cycles <= GetParam(); ++wait_cycles)
  {
    const auto sent = Session(GetParam(), wait_cycles, 60, 0.6);
    EXPECT_EQ(sent.size(), 60U / GetParam());
    EXPECT_EQ(std::count(sent.begin(), sent.end(), Joints(7, 0.6)), sent.size())
      << "after " << wait_cycles << " cycles of waiting";
  }
}
INSTANTIATE_TEST_SUITE_P(Multipliers, CommandPacketsTest, ::testing::Range(1, 6));

TEST_F(CommandPacketsTest, LowerMultiplierInTheNextSession)
{
  Session(5, 5, 14, 0.6);
  const auto sent = Session(2, 2, 60, 0.7);
  EXPECT_EQ(std::count(sent.begin(), sent.end(), Joints(7, 0.7)), 30);
}
