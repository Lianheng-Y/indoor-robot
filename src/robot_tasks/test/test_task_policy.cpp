#include <gtest/gtest.h>
#include "robot_tasks/task_policy.hpp"

using robot_tasks::State;
using robot_tasks::transition;
using robot_tasks::FailureAction;
using robot_tasks::failure_action;
using robot_tasks::WaypointAdvance;
using robot_tasks::advance_after_dwell;

TEST(TaskPolicy, PatrolPauseResumeAndStop) {
  EXPECT_EQ(transition(State::IDLE, "patrol"), State::PATROL);
  EXPECT_EQ(transition(State::PATROL, "patrol"), State::PATROL);
  EXPECT_EQ(transition(State::PATROL, "pause"), State::PAUSED);
  EXPECT_EQ(transition(State::PAUSED, "resume"), State::PATROL);
  EXPECT_EQ(transition(State::PATROL, "stop"), State::IDLE);
}

TEST(TaskPolicy, HomePreemptsAnyState) {
  EXPECT_EQ(transition(State::PATROL, "home"), State::RETURNING_HOME);
  EXPECT_EQ(transition(State::PAUSED, "home"), State::RETURNING_HOME);
  EXPECT_EQ(transition(State::IDLE, "home"), State::RETURNING_HOME);
  EXPECT_EQ(transition(State::RETURNING_HOME, "home"), State::RETURNING_HOME);
}

TEST(TaskPolicy, IgnoresInvalidOrNoOpCommands) {
  EXPECT_EQ(transition(State::IDLE, "pause"), State::IDLE);
  EXPECT_EQ(transition(State::IDLE, "resume"), State::IDLE);
  EXPECT_EQ(transition(State::PAUSED, "pause"), State::PAUSED);
  EXPECT_EQ(transition(State::PAUSED, "patrol"), State::PAUSED);
  EXPECT_EQ(transition(State::RETURNING_HOME, "pause"), State::RETURNING_HOME);
  EXPECT_EQ(transition(State::RETURNING_HOME, "resume"), State::RETURNING_HOME);
  EXPECT_EQ(transition(State::PATROL, "bogus"), State::PATROL);
  EXPECT_EQ(transition(State::PAUSED, "stop"), State::IDLE);
  EXPECT_EQ(transition(State::RETURNING_HOME, "stop"), State::IDLE);
}

TEST(TaskPolicy, RetriesWithinLimitThenFinishes) {
  EXPECT_EQ(failure_action(1, 2, false, true), FailureAction::Retry);
  EXPECT_EQ(failure_action(2, 2, false, true), FailureAction::Retry);
  EXPECT_EQ(failure_action(3, 2, false, true), FailureAction::Finish);
  EXPECT_EQ(failure_action(1, 0, false, true), FailureAction::Finish);
}

TEST(TaskPolicy, SkipsOnlyWhenEnabledAndNextWaypointExists) {
  EXPECT_EQ(failure_action(3, 2, true, true), FailureAction::Skip);
  EXPECT_EQ(failure_action(3, 2, true, false), FailureAction::Finish);
  EXPECT_EQ(failure_action(3, 2, false, true), FailureAction::Finish);
}

TEST(TaskPolicy, AdvancesAlongWaypoints) {
  EXPECT_EQ(advance_after_dwell(0, 3, false), WaypointAdvance::Next);
  EXPECT_EQ(advance_after_dwell(1, 3, false), WaypointAdvance::Next);
  EXPECT_EQ(advance_after_dwell(2, 3, false), WaypointAdvance::Complete);
  EXPECT_EQ(advance_after_dwell(2, 3, true), WaypointAdvance::Loop);
  EXPECT_EQ(advance_after_dwell(0, 1, false), WaypointAdvance::Complete);
  EXPECT_EQ(advance_after_dwell(0, 1, true), WaypointAdvance::Loop);
}
