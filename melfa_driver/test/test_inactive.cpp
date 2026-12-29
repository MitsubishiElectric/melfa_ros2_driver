//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at

//      http://www.apache.org/licenses/LICENSE-2.0

//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.

#include "pretend_controller.hpp"

// The driver is set inactive while a controller stays active and goes on writing commands, as ros2_control on
// Humble allows. An inactive driver must not send them: here the robot program runs again after the End command
// and would take every one.
TEST_F(MelfaHardwareTest, nothing_is_sent_while_inactive)
{
  robot_->run_again_after_end(true);
  cycles(20, 0.0);
  ASSERT_EQ(set_state(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive"),
            hardware_interface::return_type::OK);
  EXPECT_EQ(robot_->ends(), 1);
  robot_->forget();

  cycles(300, 0.3);
  EXPECT_EQ(robot_->moves().size(), 0u);
  EXPECT_NEAR(robot_->joint_1(), 0.0, 1e-6);
  EXPECT_EQ(state(), "inactive");
}

// With a robot program that stops at the End command nothing answers any more. The driver asked for that itself,
// so it must stay inactive instead of reporting a lost connection.
TEST_F(MelfaHardwareTest, stays_inactive_when_the_robot_program_has_ended)
{
  cycles(20, 0.0);
  ASSERT_EQ(set_state(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive"),
            hardware_interface::return_type::OK);
  cycles(300, 0.0);
  EXPECT_EQ(state(), "inactive");
}

// Setting it active again starts a new session, and commands are sent again.
TEST_F(MelfaHardwareTest, commands_are_sent_again_after_reactivation)
{
  robot_->run_again_after_end(true);
  cycles(20, 0.0);
  ASSERT_EQ(set_state(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, "inactive"),
            hardware_interface::return_type::OK);
  cycles(20, 0.0);
  ASSERT_EQ(set_state(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active"),
            hardware_interface::return_type::OK);
  robot_->forget();
  cycles(20, 0.005);
  EXPECT_EQ(robot_->moves().size(), 20u);
  EXPECT_NEAR(robot_->joint_1(), 0.005, 1e-6);
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
