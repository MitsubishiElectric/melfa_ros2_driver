//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at

//      http://www.apache.org/licenses/LICENSE-2.0

//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.

#ifndef PRETEND_CONTROLLER_HPP_
#define PRETEND_CONTROLLER_HPP_

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "melfa_driver/rt_exc_def.hpp"
#include "rclcpp/rclcpp.hpp"

/**
 * @brief Stands in for a robot controller in real-time external control (Mxt) on 127.0.0.1.
 *
 * It answers every packet with joint feedback, goes to a joint Move command at once and keeps every packet it
 * was sent. It has no filter, no speed check and no alarms: it shows what the driver sends, not what a robot does.
 */
class PretendController
{
public:
  explicit PretendController(uint16_t port)
  {
    socket_ = socket(AF_INET, SOCK_DGRAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = inet_addr("127.0.0.1");
    address.sin_port = htons(port);
    bound_ = bind(socket_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0;
    timeval timeout{ 0, 2000 };
    setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    thread_ = std::thread(&PretendController::run, this);
  }

  ~PretendController()
  {
    stop_ = true;
    thread_.join();
    close(socket_);
  }

  bool bound() const
  {
    return bound_;
  }

  /// The cable: while unplugged, packets are lost and nothing is answered.
  void plug(bool in)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    plugged_ = in;
  }

  /// What the robot program does after the driver's End command: stop for good, or run again from its first line.
  void run_again_after_end(bool again)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    again_ = again;
  }

  /// Somebody moves joint 1 by hand.
  void move_joint_1(float position)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    joints_.j1 = position;
  }

  float joint_1()
  {
    settle();
    std::lock_guard<std::mutex> lock(mutex_);
    return joints_.j1;
  }

  /// Joint 1 of every Move command received since the last forget().
  std::vector<float> moves()
  {
    settle();
    std::lock_guard<std::mutex> lock(mutex_);
    return moves_;
  }

  int ends()
  {
    settle();
    std::lock_guard<std::mutex> lock(mutex_);
    return ends_;
  }

  void forget()
  {
    settle();
    std::lock_guard<std::mutex> lock(mutex_);
    moves_.clear();
    ends_ = 0;
  }

private:
  /// Gives the receiving thread time to take the last packet sent.
  static void settle()
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  void run()
  {
    while (!stop_)
    {
      MXTCMD packet;
      sockaddr_in from{};
      socklen_t length = sizeof(from);
      ssize_t size = recvfrom(socket_, &packet, sizeof(packet), 0, reinterpret_cast<sockaddr*>(&from), &length);
      std::lock_guard<std::mutex> lock(mutex_);
      if (size != static_cast<ssize_t>(sizeof(packet)) || !plugged_)
      {
        continue;
      }
      if (packet.Command == MXT_CMD_END)
      {
        ends_++;
        running_ = again_;
        continue;
      }
      if (!running_)
      {
        continue;
      }
      if (packet.Command == MXT_CMD_MOVE && packet.SendType == MXT_TYP_JOINT)
      {
        moves_.push_back(packet.dat.jnt.j1);
        joints_ = packet.dat.jnt;
      }
      if (packet.RecvType == MXT_TYP_FB_JOINT)
      {
        packet.dat.jnt = joints_;
      }
      packet.CCount = ++count_;
      sendto(socket_, &packet, sizeof(packet), 0, reinterpret_cast<sockaddr*>(&from), length);
    }
  }

  int socket_;
  bool bound_ = false;
  std::thread thread_;
  std::atomic<bool> stop_{ false };
  std::mutex mutex_;
  bool plugged_ = true;
  bool running_ = true;
  bool again_ = false;
  JOINT joints_{};
  std::vector<float> moves_;
  int ends_ = 0;
  uint32_t count_ = 0;
};

/**
 * @brief The driver loaded as ros2_control loads it, with the robot description of test/rv7frl_ros2_control.urdf.
 */
class MelfaHardwareTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    robot_ = std::make_unique<PretendController>(10071);
    ASSERT_TRUE(robot_->bound());
    std::ifstream file(TEST_URDF);
    std::stringstream urdf;
    urdf << file.rdbuf();
    manager_ = std::make_unique<hardware_interface::ResourceManager>(urdf.str());
    ASSERT_EQ(set_state(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active"),
              hardware_interface::return_type::OK);
    joint_1_ = std::make_unique<hardware_interface::LoanedCommandInterface>(
        manager_->claim_command_interface("rv7frl_joint_1/position"));
  }

  void TearDown() override
  {
    joint_1_.reset();
    manager_.reset();
    robot_.reset();
  }

  hardware_interface::return_type set_state(uint8_t id, const std::string& label)
  {
    rclcpp_lifecycle::State target(id, label);
    return manager_->set_component_state("rv7frl", target);
  }

  std::string state()
  {
    return manager_->get_components_status()["rv7frl"].state.label();
  }

  /// Control cycles as the controller manager runs them: read, a controller writing its command, write.
  void cycles(int count, double command)
  {
    for (int i = 0; i < count; i++)
    {
      manager_->read(clock_.now(), period_);
      joint_1_->set_value(command);
      manager_->write(clock_.now(), period_);
    }
  }

  /// A move as a trajectory controller commands it: a small step every cycle.
  void move(double from, double to)
  {
    for (int i = 1; i <= 100; i++)
    {
      cycles(1, from + (to - from) * i / 100);
    }
  }

  std::unique_ptr<PretendController> robot_;
  std::unique_ptr<hardware_interface::ResourceManager> manager_;
  std::unique_ptr<hardware_interface::LoanedCommandInterface> joint_1_;
  rclcpp::Clock clock_{ RCL_STEADY_TIME };
  rclcpp::Duration period_{ 0, 3500000 };
};

#endif  // PRETEND_CONTROLLER_HPP_
