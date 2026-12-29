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

// The connection is lost in the middle of a move, somebody moves the arm by hand, and the driver is set active
// again. A controller that stayed active through all of it (ros2_control on Humble leaves it active after a read
// error) still writes the target it held. The driver must not send that target to the robot.
TEST_F(MelfaHardwareTest, old_target_is_not_sent_after_reactivation)
{
  move(0.0, 0.5);
  ASSERT_NEAR(robot_->joint_1(), 0.5, 1e-6);

  robot_->plug(false);
  cycles(150, 0.5);
  ASSERT_EQ(state(), "unconfigured");

  robot_->move_joint_1(0.0);
  robot_->plug(true);
  ASSERT_EQ(set_state(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active"),
            hardware_interface::return_type::OK);
  robot_->forget();

  cycles(20, 0.5);
  ASSERT_FALSE(robot_->moves().empty());
  for (float sent : robot_->moves())
  {
    EXPECT_NEAR(sent, 0.0, 0.01);
  }
  EXPECT_NEAR(robot_->joint_1(), 0.0, 0.01);
}

// Once a command starts from where the robot is, as a new goal does, the driver follows it again, however far it goes.
TEST_F(MelfaHardwareTest, new_goal_is_followed_after_reactivation)
{
  move(0.0, 0.5);
  robot_->plug(false);
  cycles(150, 0.5);
  robot_->move_joint_1(0.0);
  robot_->plug(true);
  ASSERT_EQ(set_state(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active"),
            hardware_interface::return_type::OK);
  cycles(20, 0.5);

  move(0.0, 0.3);
  EXPECT_NEAR(robot_->joint_1(), 0.3, 1e-6);
}

// An ordinary start is not held up: the first command is the robot's own position, and the next ones are sent as given.
TEST_F(MelfaHardwareTest, first_start_follows_commands)
{
  robot_->forget();
  cycles(1, 0.0);
  cycles(1, 0.005);
  cycles(1, 0.3);
  ASSERT_EQ(robot_->moves().size(), 3u);
  EXPECT_NEAR(robot_->moves()[2], 0.3, 1e-6);
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
