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

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <iterator>
#include <thread>

#include "kuka_sunrise_fri_driver/fri_connection.hpp"

using kuka_sunrise_fri_driver::FRIConnection;
using std::chrono::milliseconds;

namespace
{
// Stand-in for the robot application: accepts every command, one connection after the other
class RobotApplication
{
public:
  RobotApplication() : listener_(socket(AF_INET, SOCK_STREAM, 0))
  {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t size = sizeof(address);
    bind(listener_, reinterpret_cast<sockaddr *>(&address), size);
    listen(listener_, 5);
    getsockname(listener_, reinterpret_cast<sockaddr *>(&address), &size);
    port = ntohs(address.sin_port);
    thread_ = std::thread([this] { Serve(); });
  }

  ~RobotApplication()
  {
    shutdown(listener_, SHUT_RDWR);
    Stop();
    thread_.join();
    close(listener_);
  }

  // The application is stopped on the smartPAD: its end of the connection closes
  void Stop()
  {
    if (client_ >= 0)
    {
      shutdown(client_, SHUT_RDWR);
    }
  }

  int port = 0;
  std::atomic<int> answer_delay_ms{0};

private:
  void Serve()
  {
    while (true)
    {
      const int client = accept(listener_, nullptr, nullptr);
      if (client < 0)
      {
        return;
      }
      client_ = client;
      std::uint8_t command[300];
      while (recv(client, command, sizeof(command), 0) > 0)
      {
        std::this_thread::sleep_for(milliseconds(answer_delay_ms.exchange(0)));
        const std::uint8_t answer[3] = {1, command[0], 1};  // accepted, command, success
        send(client, answer, sizeof(answer), MSG_NOSIGNAL);
      }
      client_ = -1;
      close(client);
    }
  }

  int listener_;
  std::atomic<int> client_{-1};
  std::thread thread_;
};

bool WaitFor(const std::function<bool()> & condition)
{
  for (int i = 0; i < 300 && !condition(); ++i)
  {
    std::this_thread::sleep_for(milliseconds(10));
  }
  return condition();
}

int ThreadCount()
{
  return static_cast<int>(std::distance(
    std::filesystem::directory_iterator("/proc/self/task"), std::filesystem::directory_iterator()));
}

class FRIConnectionTest : public ::testing::Test
{
protected:
  bool Connect() { return connection.connect("127.0.0.1", robot.port); }

  RobotApplication robot;
  std::atomic<int> errors{0};
  FRIConnection connection{[this] { ++errors; }, [this] { ++errors; }};
};
}  // namespace

TEST_F(FRIConnectionTest, StoppedApplicationIsReportedAndCanBeConnectedAgain)
{
  for (int i = 1; i <= 10; ++i)
  {
    ASSERT_TRUE(Connect());
    ASSERT_TRUE(connection.startFRI());
    robot.Stop();
    ASSERT_TRUE(WaitFor([&] { return errors == i; }));
    EXPECT_FALSE(connection.isConnected());
    EXPECT_FALSE(connection.deactivateControl());
    ASSERT_TRUE(connection.disconnect());
  }
}

TEST_F(FRIConnectionTest, DisconnectingLeavesNothingBehindAndReportsNoError)
{
  ASSERT_TRUE(Connect());
  ASSERT_TRUE(connection.disconnect());
  const int threads = ThreadCount();
  for (int i = 0; i < 10; ++i)
  {
    ASSERT_TRUE(Connect());
    ASSERT_TRUE(connection.disconnect());
  }
  EXPECT_TRUE(WaitFor([&] { return ThreadCount() <= threads; }));
  EXPECT_EQ(errors, 0);
}

TEST_F(FRIConnectionTest, LateAnswerIsNotTakenForTheNextOne)
{
  ASSERT_TRUE(Connect());
  robot.answer_delay_ms = 13'000;  // longer than the driver waits
  EXPECT_FALSE(connection.startFRI());
  EXPECT_FALSE(connection.isConnected());
  std::this_thread::sleep_for(milliseconds(1'500));  // the answer arrives
  ASSERT_TRUE(connection.disconnect());
  ASSERT_TRUE(Connect());
  EXPECT_TRUE(connection.startFRI());
  EXPECT_TRUE(connection.endFRI());
}
