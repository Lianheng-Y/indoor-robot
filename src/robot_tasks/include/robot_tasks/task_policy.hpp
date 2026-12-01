#pragma once
#include <cstddef>
#include <string>

namespace robot_tasks {
enum class State { IDLE, PATROL, PAUSED, RETURNING_HOME };

inline State transition(State state, const std::string & command) {
  if (command == "patrol") return (state == State::PATROL || state == State::PAUSED) ? state : State::PATROL;
  if (command == "pause") return state == State::PATROL ? State::PAUSED : state;
  if (command == "resume") return state == State::PAUSED ? State::PATROL : state;
  if (command == "home") return State::RETURNING_HOME;
  if (command == "stop") return State::IDLE;
  return state;
}

enum class FailureAction { Retry, Skip, Finish };

inline FailureAction failure_action(
  int retries_after_increment, int max_retries, bool skip_on_failure, bool has_next_waypoint)
{
  if (retries_after_increment <= max_retries) return FailureAction::Retry;
  if (skip_on_failure && has_next_waypoint) return FailureAction::Skip;
  return FailureAction::Finish;
}

enum class WaypointAdvance { Next, Loop, Complete };

inline WaypointAdvance advance_after_dwell(std::size_t index, std::size_t count, bool loop) {
  if (index + 1 < count) return WaypointAdvance::Next;
  if (loop) return WaypointAdvance::Loop;
  return WaypointAdvance::Complete;
}
}
