// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <functional>
#include <string>
#include <vector>

#include "restocker_task_executor/turn_replace_machine.hpp"

namespace restocker_task_executor
{
namespace
{

using State = TurnReplaceState;
using Event = TurnReplaceEvent;
using Result = TurnReplaceResult;

// Drives the machine with a per-state verdict until it stops. Records the visited states.
struct Run
{
  std::vector<State> visited;
  TurnReplaceTransition last;
  bool held_at_any_terminal_step{false};
};

Run drive(
  TurnReplaceMachine & machine, const std::function<Event(State, std::size_t)> & verdict,
  std::size_t limit = 200)
{
  Run run;
  run.last = machine.begin();
  std::size_t steps = 0;
  while (!machine.terminal() && steps++ < limit) {
    run.visited.push_back(run.last.state);
    const Event event = verdict(run.last.state, run.last.attempt);
    run.last = machine.dispatch(event, "test");
    EXPECT_TRUE(run.last.accepted) << "state " << to_string(run.last.state);
  }
  EXPECT_TRUE(machine.terminal()) << "did not terminate";
  return run;
}

const std::vector<State> kSuccessPath{
  State::kValidate, State::kReserve, State::kPreGrasp, State::kOpenForApproach, State::kApproach,
  State::kClose, State::kAttach, State::kLift, State::kForward, State::kRecheckSpot, State::kTurn,
  State::kDescend, State::kRelease, State::kDetach, State::kRetreat, State::kReleaseReservation,
  State::kAwaitRetrack};

TEST(TurnReplaceMachine, SuccessRunsEveryLegInOrderAndEndsReleasedAndReplaced)
{
  TurnReplaceMachine machine;
  const auto run = drive(machine, [](State, std::size_t) {return Event::kSucceeded;});
  EXPECT_EQ(run.visited, kSuccessPath);
  EXPECT_EQ(run.last.state, State::kDone);
  EXPECT_EQ(run.last.result, Result::kTurnedAndReplaced);
  EXPECT_FALSE(run.last.object_held);
  EXPECT_FALSE(run.last.reservation_active);
  EXPECT_TRUE(run.last.product_displaced);
}

TEST(TurnReplaceMachine, TheProductIsHeldExactlyBetweenAttachAndDetach)
{
  TurnReplaceMachine machine;
  auto t = machine.begin();
  bool seen_held = false;
  while (!machine.terminal()) {
    const State state = t.state;
    const bool should_be_held = state == State::kLift || state == State::kForward ||
      state == State::kRecheckSpot || state == State::kTurn || state == State::kDescend ||
      state == State::kRelease || state == State::kDetach;
    EXPECT_EQ(t.object_held, should_be_held) << to_string(state);
    seen_held = seen_held || t.object_held;
    t = machine.dispatch(Event::kSucceeded);
  }
  EXPECT_TRUE(seen_held);
}

TEST(TurnReplaceMachine, ARefusedValidationNeverReservesOrMoves)
{
  TurnReplaceMachine machine;
  auto t = machine.begin();
  ASSERT_EQ(t.state, State::kValidate);
  t = machine.dispatch(Event::kRefused, "box is never accepted");
  EXPECT_EQ(t.state, State::kDone);
  EXPECT_EQ(t.result, Result::kRefusedUnchanged);
  EXPECT_FALSE(t.reservation_active);
  EXPECT_FALSE(t.object_held);
  EXPECT_FALSE(t.product_displaced);
}

TEST(TurnReplaceMachine, AnOccupiedSpotAfterTheLiftReturnsTheProductToItsOriginalPose)
{
  TurnReplaceMachine machine;
  const auto run = drive(
    machine, [](State s, std::size_t) {return s == State::kRecheckSpot ? Event::kRefused : Event::kSucceeded;});
  const std::vector<State> expected_tail{
    State::kRecheckSpot, State::kReturnOver, State::kReturnDescend, State::kRelease,
    State::kDetach, State::kRetreat, State::kReleaseReservation};
  ASSERT_GE(run.visited.size(), expected_tail.size());
  EXPECT_EQ(
    std::vector<State>(run.visited.end() - expected_tail.size(), run.visited.end()), expected_tail);
  EXPECT_EQ(run.last.result, Result::kReturnedToOriginal);
  EXPECT_FALSE(run.last.object_held);
  EXPECT_FALSE(run.last.product_displaced);
  EXPECT_FALSE(run.last.reservation_active);
}

TEST(TurnReplaceMachine, APlannerFailureAfterTheGraspReturnsTheProduct)
{
  TurnReplaceMachine machine;  // one retry: the turn fails twice, then the ladder takes over
  const auto run = drive(
    machine, [](State s, std::size_t) {return s == State::kTurn ? Event::kFailed : Event::kSucceeded;});
  EXPECT_EQ(run.last.result, Result::kReturnedToOriginal);
  EXPECT_FALSE(run.last.object_held);
  EXPECT_FALSE(run.last.product_displaced);
}

TEST(TurnReplaceMachine, ASingleTransientFailureIsRetriedAndTheCycleCompletes)
{
  TurnReplaceMachine machine;
  const auto run = drive(
    machine, [](State s, std::size_t attempt) {
      return (s == State::kTurn && attempt == 0U) ? Event::kFailed : Event::kSucceeded;
    });
  EXPECT_EQ(run.last.result, Result::kTurnedAndReplaced);
}

TEST(TurnReplaceMachine, WhenTheWayBackFailsTooTheProductIsReleasedWhereItStandsAndReportedDisplaced)
{
  TurnReplaceMachine machine;
  const auto run = drive(
    machine, [](State s, std::size_t) {
      return (s == State::kTurn || s == State::kReturnOver) ? Event::kFailed : Event::kSucceeded;
    });
  EXPECT_EQ(run.last.result, Result::kDisplacedReleased);
  EXPECT_FALSE(run.last.object_held);
  EXPECT_TRUE(run.last.product_displaced);
  EXPECT_FALSE(run.last.reservation_active);
}

TEST(TurnReplaceMachine, AReleaseFailureIsRetriedThenReportedAsTheOnlyHeldEnd)
{
  TurnReplaceMachine machine;
  const auto run = drive(
    machine, [](State s, std::size_t) {return s == State::kRelease ? Event::kFailed : Event::kSucceeded;});
  EXPECT_EQ(run.last.result, Result::kHeldOperatorRequired);
  EXPECT_TRUE(run.last.object_held);
  EXPECT_TRUE(run.last.reservation_active);
}

TEST(TurnReplaceMachine, ADetachFailureAfterTheJawsOpenIsAlsoHeldOperatorRequired)
{
  TurnReplaceMachine machine;
  const auto run = drive(
    machine, [](State s, std::size_t) {return s == State::kDetach ? Event::kFailed : Event::kSucceeded;});
  EXPECT_EQ(run.last.result, Result::kHeldOperatorRequired);
  EXPECT_TRUE(run.last.object_held);
}

TEST(TurnReplaceMachine, AFailedGraspOpensTheJawsAndBacksOutLeavingTheProductUntouched)
{
  TurnReplaceMachine machine;
  const auto run = drive(
    machine, [](State s, std::size_t) {return s == State::kAttach ? Event::kFailed : Event::kSucceeded;});
  const std::vector<State> tail{
    State::kAttach, State::kAttach, State::kOpenForEscape, State::kEscapeRetreat,
    State::kReleaseReservation};
  ASSERT_GE(run.visited.size(), tail.size());
  EXPECT_EQ(std::vector<State>(run.visited.end() - tail.size(), run.visited.end()), tail);
  EXPECT_EQ(run.last.result, Result::kFailedUnchanged);
  EXPECT_FALSE(run.last.object_held);
  EXPECT_FALSE(run.last.product_displaced);
}

TEST(TurnReplaceMachine, AnIndeterminateAttachStopsEverythingAndKeepsTheReservation)
{
  TurnReplaceMachine machine;
  const auto run = drive(
    machine, [](State s, std::size_t) {return s == State::kAttach ? Event::kIndeterminate : Event::kSucceeded;});
  EXPECT_EQ(run.last.result, Result::kHeldOperatorRequired);
  EXPECT_TRUE(run.last.reservation_active);
}

TEST(TurnReplaceMachine, RetrackFailureStillReleasesTheReservationAndSaysSo)
{
  TurnReplaceMachine machine;
  const auto run = drive(
    machine, [](State s, std::size_t) {return s == State::kAwaitRetrack ? Event::kFailed : Event::kSucceeded;});
  EXPECT_EQ(run.last.result, Result::kReplacedNotRetracked);
  EXPECT_FALSE(run.last.reservation_active);
}

TEST(TurnReplaceMachine, CancelWhileHeldReturnsTheProductAndNeverLeavesItHeld)
{
  TurnReplaceMachine machine;
  auto t = machine.begin();
  while (t.state != State::kForward) {
    t = machine.dispatch(Event::kSucceeded);
  }
  t = machine.dispatch(Event::kCancelRequested);
  EXPECT_EQ(t.state, State::kReturnOver);
  while (!machine.terminal()) {
    t = machine.dispatch(Event::kSucceeded);
  }
  EXPECT_EQ(t.result, Result::kReturnedToOriginal);
  EXPECT_FALSE(t.object_held);
}

TEST(TurnReplaceMachine, CancelBeforeTheGraspReportsCanceledAndReleasesTheReservation)
{
  TurnReplaceMachine machine;
  auto t = machine.begin();
  t = machine.dispatch(Event::kSucceeded);  // validate
  t = machine.dispatch(Event::kSucceeded);  // reserve
  ASSERT_EQ(t.state, State::kPreGrasp);
  t = machine.dispatch(Event::kCancelRequested);
  EXPECT_EQ(t.state, State::kReleaseReservation);
  t = machine.dispatch(Event::kSucceeded);
  EXPECT_EQ(t.result, Result::kCanceled);
  EXPECT_FALSE(t.reservation_active);
}

// The promise of the whole feature, checked at every leg: whichever leg fails (persistently),
// the machine terminates, and the product is released unless the release itself is what failed.
TEST(TurnReplaceMachine, NoPersistentFailureAtAnyLegEverEndsWithTheProductHeldExceptAFailedRelease)
{
  for (std::size_t failing = 0; failing < kSuccessPath.size(); ++failing) {
    for (const bool also_fail_return : {false, true}) {
      TurnReplaceMachine machine;
      const State bad = kSuccessPath[failing];
      const auto run = drive(
        machine, [&](State s, std::size_t) {
          if (s == bad) {return Event::kFailed;}
          if (also_fail_return && (s == State::kReturnOver || s == State::kReturnDescend)) {
            return Event::kFailed;
          }
          return Event::kSucceeded;
        });
      const bool release_leg = bad == State::kRelease || bad == State::kDetach;
      if (release_leg) {
        EXPECT_EQ(run.last.result, Result::kHeldOperatorRequired) << to_string(bad);
        EXPECT_TRUE(run.last.object_held) << to_string(bad);
      } else {
        EXPECT_FALSE(run.last.object_held) << "failing " << to_string(bad);
        EXPECT_NE(run.last.result, Result::kHeldOperatorRequired) << "failing " << to_string(bad);
      }
      EXPECT_NE(run.last.result, Result::kNone) << to_string(bad);
    }
  }
}

}  // namespace
}  // namespace restocker_task_executor
