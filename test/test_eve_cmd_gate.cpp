// Copyright 2026 eve autonomy inc. All Rights Reserved.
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

// Unit tests of the AcceptStart decision in eve_cmd_gate.
// The decision uses three topics:
//   - /autoware_state_machine/state            (onStateMachine)
//   - /autoware_state_machine/state_sound_done (onStateSoundDone)
//   - /api/motion/state                        (onMotionState)
// The callbacks are called directly in a deterministic order, and
// /api/motion/accept_start is answered by a fake server node.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>

#include "eve_cmd_gate/eve_cmd_gate.hpp"

namespace eve_cmd_gate
{

using namespace std::chrono_literals;
using AcceptStart = autoware_adapi_v1_msgs::srv::AcceptStart;
using MotionState = autoware_adapi_v1_msgs::msg::MotionState;
using StateMachine = autoware_state_machine_msgs::msg::StateMachine;
using StateSoundDone = autoware_state_machine_msgs::msg::StateSoundDone;

// Fake /api/motion/accept_start server (substitute of /adapi/node/motion)
class FakeMotionNode : public rclcpp::Node
{
public:
  FakeMotionNode()
  : Node("fake_motion_node")
  {
    srv_ = create_service<AcceptStart>(
      "/api/motion/accept_start",
      [this](
        const AcceptStart::Request::SharedPtr,
        const AcceptStart::Response::SharedPtr response) {
        ++call_count;
        response->status.success = respond_success;
        if (!respond_success) {
          response->status.code = AcceptStart::Response::ERROR_NOT_STARTING;
          response->status.message = "The motion state is not starting";
        }
      });
  }

  std::atomic<int> call_count{0};
  std::atomic<bool> respond_success{true};

private:
  rclcpp::Service<AcceptStart>::SharedPtr srv_;
};

// Test fixture. This class is a friend of EveCmdGate, so it can call the private callbacks.
class EveCmdGateTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    gate_ = std::make_shared<EveCmdGate>(rclcpp::NodeOptions());
    motion_ = std::make_shared<FakeMotionNode>();
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(gate_);
    executor_->add_node(motion_);
    ASSERT_TRUE(gate_->cli_accept_start_->wait_for_service(5s));
  }

  void TearDown() override
  {
    executor_.reset();
    motion_.reset();
    gate_.reset();
    rclcpp::shutdown();
  }

  // ----- input helpers (call the callbacks of EveCmdGate directly) -----
  void inputState(uint16_t state)
  {
    auto msg = std::make_shared<StateMachine>();
    msg->service_layer_state = state;
    gate_->onStateMachine(msg);
  }

  void inputSoundDone(uint16_t state, bool done = true)
  {
    auto msg = std::make_shared<StateSoundDone>();
    msg->state = state;
    msg->done = done;
    gate_->onStateSoundDone(msg);
  }

  void inputMotion(uint16_t state)
  {
    auto msg = std::make_shared<MotionState>();
    msg->state = state;
    gate_->onMotionState(msg);
  }

  // ----- spin helpers -----
  // Spin until the condition becomes true or timeout.
  bool spinUntil(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 2s)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor_->spin_some(10ms);
      if (condition()) {
        return true;
      }
    }
    return condition();
  }

  // Spin for a while (used to confirm that nothing is called).
  void spinFor(std::chrono::milliseconds duration = 300ms)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor_->spin_some(10ms);
    }
  }

  // Wait for the accept_start response to be processed by eve_cmd_gate.
  bool waitAcceptStartDone(int expected_count)
  {
    return spinUntil(
      [this, expected_count]() {
        return motion_->call_count == expected_count && !gate_->is_calling_accept_start_;
      });
  }

  // ----- accessors of private members -----
  bool flag() const {return gate_->sound_done_for_restart_;}
  bool busy() const {return gate_->is_calling_accept_start_;}
  uint16_t serviceLayerState() const {return gate_->service_layer_state_;}
  uint16_t motionState() const {return gate_->motion_state_;}
  bool isEngageAccepted() const {return gate_->is_engage_accepted_;}
  int callCount() const {return motion_->call_count;}

  std::shared_ptr<EveCmdGate> gate_;
  std::shared_ptr<FakeMotionNode> motion_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

// =====================================================================
// Initial state
// =====================================================================
TEST_F(EveCmdGateTest, InitialState)
{
  EXPECT_FALSE(flag());
  EXPECT_FALSE(busy());
  EXPECT_EQ(serviceLayerState(), StateMachine::STATE_UNDEFINED);
  EXPECT_EQ(motionState(), MotionState::UNKNOWN);
  EXPECT_FALSE(isEngageAccepted());
}

// =====================================================================
// onStateMachine: flag clear timing
// =====================================================================
TEST_F(EveCmdGateTest, StateMachine_KeepFlagOnlyIn304)
{
  inputState(StateMachine::STATE_INFORM_ENGAGE);
  inputMotion(MotionState::STOPPED);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  ASSERT_TRUE(flag());

  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);  // 304: keep
  EXPECT_TRUE(flag());
  EXPECT_EQ(serviceLayerState(), StateMachine::STATE_INSTRUCT_ENGAGE);
}

TEST_F(EveCmdGateTest, StateMachine_ClearFlagExcept304)
{
  const uint16_t states[] = {
    StateMachine::STATE_RUNNING,
    StateMachine::STATE_INFORM_ENGAGE,
    StateMachine::STATE_INFORM_RESTART,
    StateMachine::STATE_STOP_DUETO_APPROACHING_OBSTACLE,
    StateMachine::STATE_STOP_DUETO_SURROUNDING_PROXIMITY,
    StateMachine::STATE_STOP_DUETO_TRAFFIC_CONDITION,
    StateMachine::STATE_EMERGENCY_STOP,
    StateMachine::STATE_ARRIVED_GOAL,
  };
  for (const auto state : states) {
    inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
    inputMotion(MotionState::STOPPED);
    inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
    ASSERT_TRUE(flag());

    inputState(state);
    EXPECT_FALSE(flag()) << "state: " << state;
  }
  spinFor();
  EXPECT_EQ(callCount(), 0);
}

// =====================================================================
// onStateSoundDone: matching with the state of autoware_state_machine
// =====================================================================
TEST_F(EveCmdGateTest, SoundDone301_AcceptedIn301)
{
  inputMotion(MotionState::STOPPED);
  inputState(StateMachine::STATE_INFORM_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  EXPECT_TRUE(flag());
}

TEST_F(EveCmdGateTest, SoundDone301_AcceptedIn304_OrderSwapped)
{
  // state 304 arrives before sound_done 301 (observed in CR-001-0056)
  inputMotion(MotionState::STOPPED);
  inputState(StateMachine::STATE_INFORM_ENGAGE);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  EXPECT_TRUE(flag());
}

TEST_F(EveCmdGateTest, SoundDone301_IgnoredInOtherState)
{
  // e.g. UC-007: 404 arrives before sound_done 301
  inputMotion(MotionState::STOPPED);
  inputState(StateMachine::STATE_STOP_DUETO_SURROUNDING_PROXIMITY);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  EXPECT_FALSE(flag());
}

TEST_F(EveCmdGateTest, SoundDone450_AcceptedOnlyIn450)
{
  inputMotion(MotionState::STOPPED);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_RESTART);
  EXPECT_FALSE(flag());

  inputState(StateMachine::STATE_INFORM_RESTART);
  inputSoundDone(StateMachine::STATE_INFORM_RESTART);
  EXPECT_TRUE(flag());
}

TEST_F(EveCmdGateTest, SoundDone_IgnoredWhenDoneIsFalse)
{
  inputMotion(MotionState::STARTING);
  inputState(StateMachine::STATE_INFORM_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE, false);
  EXPECT_FALSE(flag());
  spinFor();
  EXPECT_EQ(callCount(), 0);
}

TEST_F(EveCmdGateTest, SoundDone_IgnoredForOtherSound)
{
  inputMotion(MotionState::STARTING);
  inputState(StateMachine::STATE_CHECK_NODE_ALIVE);
  inputSoundDone(StateMachine::STATE_CHECK_NODE_ALIVE);
  EXPECT_FALSE(flag());
  spinFor();
  EXPECT_EQ(callCount(), 0);
}

// =====================================================================
// Sequences
// =====================================================================

// 3. Normal 1: STARTING -> 301 (L221-222) -> sound_done 301 -> AcceptStart
TEST_F(EveCmdGateTest, Sequence_Normal1_InformEngage)
{
  inputMotion(MotionState::STARTING);
  inputState(StateMachine::STATE_INFORM_ENGAGE);
  spinFor();
  EXPECT_EQ(callCount(), 0);  // not during the sound

  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  ASSERT_TRUE(waitAcceptStartDone(1));
  EXPECT_FALSE(flag());
  EXPECT_TRUE(isEngageAccepted());

  inputMotion(MotionState::MOVING);
  inputState(StateMachine::STATE_RUNNING);
  spinFor();
  EXPECT_EQ(callCount(), 1);
}

// 4. Normal 2: 301 (pending, STOPPED) -> STARTING during the sound -> sound_done 301 -> 304
TEST_F(EveCmdGateTest, Sequence_Normal2_InstructEngage_StartingDuringSound)
{
  inputMotion(MotionState::STOPPED);
  inputState(StateMachine::STATE_INFORM_ENGAGE);
  inputMotion(MotionState::STARTING);
  spinFor();
  EXPECT_EQ(callCount(), 0);  // not during the sound

  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  ASSERT_TRUE(waitAcceptStartDone(1));
  EXPECT_FALSE(flag());
  EXPECT_TRUE(isEngageAccepted());
}

// 5. Semi-normal (CR-001): sound ends while STOPPED -> 304 -> STARTING (304 unchanged)
TEST_F(EveCmdGateTest, Sequence_CR001_InstructEngage_StartingAfterSound)
{
  inputMotion(MotionState::MOVING);  // initial value just after launch
  inputState(StateMachine::STATE_INFORM_ENGAGE);
  inputMotion(MotionState::STOPPED);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  spinFor();
  EXPECT_EQ(callCount(), 0);
  EXPECT_TRUE(flag());  // kept in 304

  // engage -> STARTING. autoware_state_machine stays 304 and publishes nothing.
  inputMotion(MotionState::STARTING);
  ASSERT_TRUE(waitAcceptStartDone(1));
  EXPECT_FALSE(flag());
  EXPECT_TRUE(isEngageAccepted());
}

// 6. Normal 3 (UC-007): stop by obstacle before the first move -> 450 -> sound_done 450
TEST_F(EveCmdGateTest, Sequence_Normal3_InformRestart)
{
  inputMotion(MotionState::STOPPED);
  inputState(StateMachine::STATE_INFORM_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);  // flag is set while STOPPED
  ASSERT_TRUE(flag());
  inputState(StateMachine::STATE_STOP_DUETO_SURROUNDING_PROXIMITY);  // 404: clear
  EXPECT_FALSE(flag());
  inputState(StateMachine::STATE_STOP_DUETO_APPROACHING_OBSTACLE);  // 403
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);  // 304

  // STARTING and 450 (either order). Must not start during the restart sound.
  inputMotion(MotionState::STARTING);
  inputState(StateMachine::STATE_INFORM_RESTART);
  spinFor();
  EXPECT_EQ(callCount(), 0);

  inputSoundDone(StateMachine::STATE_INFORM_RESTART);
  ASSERT_TRUE(waitAcceptStartDone(1));
  EXPECT_FALSE(flag());
  EXPECT_TRUE(isEngageAccepted());
}

// Restart after moving (driving_session_had_moving_ = true)
TEST_F(EveCmdGateTest, Sequence_RestartAfterMoving)
{
  inputMotion(MotionState::MOVING);
  inputState(StateMachine::STATE_RUNNING);
  inputMotion(MotionState::STOPPED);
  inputState(StateMachine::STATE_STOP_DUETO_TRAFFIC_CONDITION);
  inputState(StateMachine::STATE_INFORM_RESTART);
  inputMotion(MotionState::STARTING);
  spinFor();
  EXPECT_EQ(callCount(), 0);

  inputSoundDone(StateMachine::STATE_INFORM_RESTART);
  ASSERT_TRUE(waitAcceptStartDone(1));
}

// Regression of PR #11: an old flag must not start the vehicle during the restart sound
TEST_F(EveCmdGateTest, Regression_OldFlagDoesNotStartDuringRestartSound)
{
  inputMotion(MotionState::STOPPED);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  ASSERT_TRUE(flag());

  // 450 arrives before STARTING
  inputState(StateMachine::STATE_INFORM_RESTART);
  inputMotion(MotionState::STARTING);
  spinFor();
  EXPECT_EQ(callCount(), 0);
}

// =====================================================================
// tryCallAcceptStart: response handling and guard
// =====================================================================
TEST_F(EveCmdGateTest, AcceptStart_FailureKeepsFlagAndRetriesOnNextStarting)
{
  motion_->respond_success = false;
  inputMotion(MotionState::STARTING);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  ASSERT_TRUE(waitAcceptStartDone(1));
  EXPECT_TRUE(flag());  // kept for retry
  EXPECT_FALSE(isEngageAccepted());

  motion_->respond_success = true;
  inputMotion(MotionState::STOPPED);
  inputMotion(MotionState::STARTING);
  ASSERT_TRUE(waitAcceptStartDone(2));
  EXPECT_FALSE(flag());
  EXPECT_TRUE(isEngageAccepted());
}

TEST_F(EveCmdGateTest, AcceptStart_NotCalledTwiceWhileWaitingResponse)
{
  inputMotion(MotionState::STARTING);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);  // request sent
  EXPECT_TRUE(busy());

  // Another trigger before the response is processed
  inputMotion(MotionState::STARTING);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);

  ASSERT_TRUE(waitAcceptStartDone(1));
  spinFor();
  EXPECT_EQ(callCount(), 1);
}

TEST_F(EveCmdGateTest, AcceptStart_GuardReleasedWhenMotionLeavesStarting)
{
  inputMotion(MotionState::STARTING);
  inputState(StateMachine::STATE_INSTRUCT_ENGAGE);
  inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
  EXPECT_TRUE(busy());

  inputMotion(MotionState::STOPPED);
  EXPECT_FALSE(busy());
}

TEST_F(EveCmdGateTest, AcceptStart_NotCalledWhenNotStarting)
{
  const uint16_t motions[] = {MotionState::UNKNOWN, MotionState::STOPPED, MotionState::MOVING};
  for (const auto motion : motions) {
    inputMotion(motion);
    inputState(StateMachine::STATE_INFORM_ENGAGE);
    inputSoundDone(StateMachine::STATE_INFORM_ENGAGE);
    EXPECT_FALSE(busy()) << "motion: " << motion;
  }
  spinFor();
  EXPECT_EQ(callCount(), 0);
}

}  // namespace eve_cmd_gate
