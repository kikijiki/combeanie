// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <functional>
#include <string>
#include <utility>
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


// ---- CMB-117B staging: the held carry and turn are runs of legs, the ladder retraces them ----------

TurnReplaceConfig staged_config(std::size_t carry = 3U, std::size_t turn = 4U)
{
  TurnReplaceConfig config;
  config.staged = true;
  config.carry_legs = carry;
  config.turn_legs = turn;
  return config;
}

struct StagedRun
{
  std::vector<std::pair<State, std::size_t>> steps;  // state and its leg index
  TurnReplaceTransition last;
};

// `fail_at` names the state and leg whose first `failures` attempts report kFailed (or `event`).
StagedRun drive_staged(
  TurnReplaceMachine & machine, State fail_state, std::size_t fail_leg, std::size_t failures,
  Event failure_event = Event::kFailed)
{
  StagedRun run;
  run.last = machine.begin();
  std::size_t hits = 0U;
  for (std::size_t guard = 0U; !machine.terminal() && guard < 400U; ++guard) {
    run.steps.emplace_back(run.last.state, run.last.leg);
    const bool fail = run.last.state == fail_state && run.last.leg == fail_leg && hits < failures;
    if (fail) {++hits;}
    run.last = machine.dispatch(fail ? failure_event : Event::kSucceeded, "test");
    EXPECT_TRUE(run.last.accepted) << to_string(run.last.state);
  }
  EXPECT_TRUE(machine.terminal());
  return run;
}

std::size_t count_state(const StagedRun & run, State state)
{
  std::size_t n = 0U;
  for (const auto & [s, leg] : run.steps) {
    if (s == state) {++n;}
  }
  return n;
}

TEST(StagedTurnReplaceMachine, TheCarryAndTheTurnAreRunsOfLegsAndTheCycleCompletes)
{
  TurnReplaceMachine machine(staged_config());
  const auto run = drive_staged(machine, State::kDone, 0U, 0U);
  EXPECT_EQ(count_state(run, State::kForward), 3U);
  EXPECT_EQ(count_state(run, State::kTurn), 4U);
  EXPECT_EQ(count_state(run, State::kRecheckSpot), 1U);
  EXPECT_EQ(count_state(run, State::kReturnOver), 0U);
  EXPECT_EQ(run.last.result, Result::kTurnedAndReplaced);
  // The legs are numbered from zero inside their run.
  std::vector<std::size_t> turn_legs;
  for (const auto & [s, leg] : run.steps) {
    if (s == State::kTurn) {turn_legs.push_back(leg);}
  }
  EXPECT_EQ(turn_legs, (std::vector<std::size_t>{0U, 1U, 2U, 3U}));
}

TEST(StagedTurnReplaceMachine, TheStagedLegsAreStraightLinesEvenOnTheWayBack)
{
  TurnReplaceMachine machine(staged_config());
  auto t = machine.begin();
  while (t.state != State::kForward) {t = machine.dispatch(Event::kSucceeded);}
  EXPECT_EQ(t.command, TurnReplaceCommand::kMoveLinear);
  EXPECT_EQ(t.leg_count, 3U);
  TurnReplaceMachine failing(staged_config());
  t = failing.begin();
  while (t.state != State::kTurn) {t = failing.dispatch(Event::kSucceeded);}
  t = failing.dispatch(Event::kFailed);   // retried once
  t = failing.dispatch(Event::kFailed);   // then the ladder
  ASSERT_EQ(t.state, State::kReturnOver);
  EXPECT_EQ(t.command, TurnReplaceCommand::kMoveLinear);
}

TEST(StagedTurnReplaceMachine, AFailureAtATurnLegRetracesEveryHeldLegBeforeTheDescent)
{
  TurnReplaceMachine machine(staged_config());
  // Lift, 3 carry legs and 2 turn legs are done: 6 held legs, so 5 legs back to the lift pose.
  const auto run = drive_staged(machine, State::kTurn, 2U, 99U);
  EXPECT_EQ(count_state(run, State::kReturnOver), 5U);
  EXPECT_EQ(count_state(run, State::kReturnDescend), 1U);
  EXPECT_EQ(run.last.result, Result::kReturnedToOriginal);
  EXPECT_FALSE(run.last.object_held);
  EXPECT_FALSE(run.last.reservation_active);
  std::vector<std::size_t> back;
  for (const auto & [s, leg] : run.steps) {
    if (s == State::kReturnOver) {back.push_back(leg);}
  }
  EXPECT_EQ(back, (std::vector<std::size_t>{0U, 1U, 2U, 3U, 4U}));
}

TEST(StagedTurnReplaceMachine, AFailureInTheFirstCarryLegGoesBackDownWithoutAnyReturnLeg)
{
  TurnReplaceMachine machine(staged_config());
  const auto run = drive_staged(machine, State::kForward, 0U, 99U);
  EXPECT_EQ(count_state(run, State::kReturnOver), 0U);
  EXPECT_EQ(count_state(run, State::kReturnDescend), 1U);
  EXPECT_EQ(run.last.result, Result::kReturnedToOriginal);
}

TEST(StagedTurnReplaceMachine, AFailureAtTheLiftReturnsDownWithoutLegs)
{
  TurnReplaceMachine machine(staged_config());
  const auto run = drive_staged(machine, State::kLift, 0U, 99U);
  EXPECT_EQ(count_state(run, State::kReturnOver), 0U);
  EXPECT_EQ(count_state(run, State::kReturnDescend), 1U);
  EXPECT_EQ(run.last.result, Result::kReturnedToOriginal);
}

TEST(StagedTurnReplaceMachine, ATransientFailureOfOneLegRetriesThatLegAndTheCycleCompletes)
{
  TurnReplaceMachine machine(staged_config());
  const auto run = drive_staged(machine, State::kForward, 1U, 1U);
  EXPECT_EQ(count_state(run, State::kForward), 4U);  // three legs plus one retry
  EXPECT_EQ(run.last.result, Result::kTurnedAndReplaced);
}

TEST(StagedTurnReplaceMachine, AFailedWayBackReleasesWhereTheProductStandsAndNeverLeavesItHeld)
{
  TurnReplaceMachine machine(staged_config());
  auto t = machine.begin();
  while (t.state != State::kTurn) {t = machine.dispatch(Event::kSucceeded);}
  t = machine.dispatch(Event::kFailed);
  t = machine.dispatch(Event::kFailed);
  ASSERT_EQ(t.state, State::kReturnOver);
  t = machine.dispatch(Event::kFailed);
  t = machine.dispatch(Event::kFailed);
  EXPECT_EQ(t.state, State::kRelease);
  while (!machine.terminal()) {t = machine.dispatch(Event::kSucceeded);}
  EXPECT_EQ(t.result, Result::kDisplacedReleased);
  EXPECT_FALSE(t.object_held);
}

TEST(StagedTurnReplaceMachine, ASpotTakenWhileCarryingSendsTheProductBackTheWayItCame)
{
  TurnReplaceMachine machine(staged_config());
  const auto run = drive_staged(machine, State::kRecheckSpot, 0U, 1U, Event::kRefused);
  EXPECT_EQ(count_state(run, State::kTurn), 0U);
  EXPECT_EQ(count_state(run, State::kReturnOver), 3U);  // lift + 3 carry legs = 4 held legs, 3 back
  EXPECT_EQ(run.last.result, Result::kReturnedToOriginal);
}

TEST(StagedTurnReplaceMachine, ACycleWhosePreGraspFindsNoBranchIsDeclinedNotFailed)
{
  TurnReplaceMachine machine(staged_config());
  const auto run = drive_staged(machine, State::kPreGrasp, 0U, 1U, Event::kDeclined);
  EXPECT_EQ(run.last.result, Result::kDeclinedUnchanged);
  EXPECT_FALSE(run.last.object_held);
  EXPECT_FALSE(run.last.reservation_active);
  EXPECT_FALSE(run.last.product_displaced);
  EXPECT_EQ(count_state(run, State::kApproach), 0U);
  EXPECT_EQ(count_state(run, State::kReleaseReservation), 1U);
}

TEST(StagedTurnReplaceMachine, ADeclineIsOnlyMeaningfulAtThePreGrasp)
{
  TurnReplaceMachine machine(staged_config());
  auto t = machine.begin();
  t = machine.dispatch(Event::kDeclined);
  EXPECT_FALSE(t.accepted);
}

TEST(StagedTurnReplaceMachine, CancelInTheMiddleOfTheTurnRetracesAndNeverLeavesTheProductHeld)
{
  TurnReplaceMachine machine(staged_config());
  auto t = machine.begin();
  while (t.state != State::kTurn) {t = machine.dispatch(Event::kSucceeded);}
  t = machine.dispatch(Event::kSucceeded);  // turn leg 0 done
  t = machine.dispatch(Event::kCancelRequested);
  ASSERT_EQ(t.state, State::kReturnOver);
  EXPECT_EQ(t.leg_count, 4U);  // lift, 3 carry and 1 turn leg: 5 held legs, 4 back
  while (!machine.terminal()) {t = machine.dispatch(Event::kSucceeded);}
  EXPECT_EQ(t.result, Result::kReturnedToOriginal);
  EXPECT_FALSE(t.object_held);
}

TEST(StagedTurnReplaceMachine, ATurnlessStagingCycleSkipsTheTurnState)
{
  TurnReplaceMachine machine(staged_config(3U, 0U));
  const auto run = drive_staged(machine, State::kDone, 0U, 0U);
  EXPECT_EQ(count_state(run, State::kTurn), 0U);
  EXPECT_EQ(run.last.result, Result::kTurnedAndReplaced);
}

TEST(StagedTurnReplaceMachine, TheUnstagedMachineIsUnchanged)
{
  TurnReplaceMachine machine;
  const auto run = drive_staged(machine, State::kDone, 0U, 0U);
  EXPECT_EQ(count_state(run, State::kForward), 1U);
  EXPECT_EQ(count_state(run, State::kTurn), 1U);
  auto t = TurnReplaceMachine().begin();
  EXPECT_EQ(t.leg_count, 0U);
}

// ---- CMB-117B: how a cycle's reservation is released (pilot 3: a returned cycle left the campaign blocked) ------------

// Drives to the reservation release and returns what the machine says about the product there.
TurnReplaceTransition run_to_release(
  TurnReplaceMachine & machine, const std::function<Event(State, std::size_t)> & verdict)
{
  auto t = machine.begin();
  for (std::size_t guard = 0U; guard < 400U && !machine.terminal(); ++guard) {
    if (t.state == State::kReleaseReservation) {return t;}
    t = machine.dispatch(verdict(t.state, t.attempt), "test");
  }
  return t;
}

TEST(TurnReplaceRelease, AFullyReturnedCycleEntersTheReleaseWithNothingHeldAndNothingDisplaced)
{
  for (const bool staged : {false, true}) {
    TurnReplaceConfig config;
    config.staged = staged;
    TurnReplaceMachine machine(config);
    // The turn fails (twice: retried once), the way back succeeds.
    const auto t = run_to_release(
      machine, [](State s, std::size_t) {
        return s == State::kTurn ? Event::kFailed : Event::kSucceeded;
      });
    ASSERT_EQ(t.state, State::kReleaseReservation) << staged;
    EXPECT_EQ(t.pending_result, Result::kReturnedToOriginal) << staged;
    EXPECT_FALSE(t.object_held) << staged;
    EXPECT_FALSE(t.product_displaced) << staged;
    EXPECT_TRUE(t.reservation_active) << staged;
  }
}

TEST(TurnReplaceRelease, ACycleThatCouldNotGoBackEntersTheReleaseDisplaced)
{
  TurnReplaceMachine machine;
  const auto t = run_to_release(
    machine, [](State s, std::size_t) {
      return (s == State::kTurn || s == State::kReturnOver || s == State::kReturnDescend) ?
             Event::kFailed : Event::kSucceeded;
    });
  ASSERT_EQ(t.state, State::kReleaseReservation);
  EXPECT_EQ(t.pending_result, Result::kDisplacedReleased);
  EXPECT_TRUE(t.product_displaced);
  EXPECT_FALSE(t.object_held);
}

TEST(TurnReplaceRelease, OnlyACleanEndOrAFullyReturnedProductReleasesAsSucceeded)
{
  // Never grasped: the reservation is canceled, whatever the result.
  EXPECT_EQ(
    release_kind_for(Result::kFailedUnchanged, false, false, false), ReleaseKind::kCanceled);
  EXPECT_EQ(
    release_kind_for(Result::kRefusedUnchanged, false, false, false), ReleaseKind::kCanceled);
  // Grasped and set down at the target: the clean end.
  EXPECT_EQ(
    release_kind_for(Result::kTurnedAndReplaced, true, false, false), ReleaseKind::kSucceeded);
  // Grasped, failed, and the way back succeeded with nothing held and the product back: a free release may succeed.
  EXPECT_EQ(
    release_kind_for(Result::kReturnedToOriginal, true, false, false), ReleaseKind::kSucceeded);
  // ... but not when the product is displaced or held, or the return was not complete.
  EXPECT_EQ(
    release_kind_for(Result::kReturnedToOriginal, true, true, false), ReleaseKind::kFailedSafe);
  EXPECT_EQ(
    release_kind_for(Result::kReturnedToOriginal, true, false, true), ReleaseKind::kFailedSafe);
  EXPECT_EQ(
    release_kind_for(Result::kDisplacedReleased, true, true, false), ReleaseKind::kFailedSafe);
  EXPECT_EQ(
    release_kind_for(Result::kDisplacedReleased, true, false, false), ReleaseKind::kFailedSafe);
  EXPECT_EQ(
    release_kind_for(Result::kHeldOperatorRequired, true, false, true), ReleaseKind::kFailedSafe);
  EXPECT_EQ(
    release_kind_for(Result::kReplacedNotRetracked, true, false, false), ReleaseKind::kFailedSafe);
  EXPECT_EQ(
    release_kind_for(Result::kCanceled, true, true, false), ReleaseKind::kFailedSafe);
  // A cancel that returned the product cleanly is a returned product too.
  EXPECT_EQ(
    release_kind_for(Result::kReturnedToOriginal, true, false, false), ReleaseKind::kSucceeded);
}

// ---- CMB-126: the discard surface ---------------------------------------------------------------

TurnReplaceConfig discard_config()
{
  TurnReplaceConfig config;
  config.discard = true;
  return config;
}

TEST(DiscardTurnReplaceMachine, ADiscardCycleEndsDiscardedWithoutWaitingForARetrack)
{
  TurnReplaceMachine machine(discard_config());
  const auto run = drive(machine, [](State, std::size_t) {return Event::kSucceeded;});
  EXPECT_EQ(run.last.state, State::kDone);
  EXPECT_EQ(run.last.result, Result::kDiscarded);
  EXPECT_EQ(std::string(to_string(run.last.result)), "discarded");
  EXPECT_FALSE(run.last.object_held);
  EXPECT_FALSE(run.last.reservation_active);
  EXPECT_TRUE(run.last.product_displaced);
  for (const State state : run.visited) {
    EXPECT_NE(state, State::kAwaitRetrack);
  }
}

TEST(DiscardTurnReplaceMachine, ADiscardCycleHoldsTheProductExactlyBetweenAttachAndDetach)
{
  TurnReplaceMachine machine(discard_config());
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
  EXPECT_EQ(t.result, Result::kDiscarded);
}

TEST(DiscardTurnReplaceMachine, ACleanBoxReleaseCommitsTheDiscardDisposition)
{
  TurnReplaceMachine machine(discard_config());
  auto t = machine.begin();
  bool saw_detach = false;
  while (!machine.terminal()) {
    if (t.state == State::kDetach) {
      saw_detach = true;
      EXPECT_TRUE(t.discard_release);
    }
    t = machine.dispatch(Event::kSucceeded, "test");
  }
  EXPECT_TRUE(saw_detach);
  EXPECT_EQ(t.result, Result::kDiscarded);
}

TEST(DiscardTurnReplaceMachine, ADiscardThatReturnsToThePadDoesNotCommitTheDiscardDisposition)
{
  // Every held leg that can enter the return ladder. The detach it reaches must be the ordinary
  // free release: the product is physically back at the original pose, never in the box.
  for (const State failing : {
      State::kLift, State::kForward, State::kRecheckSpot, State::kTurn, State::kDescend})
  {
    TurnReplaceMachine machine(discard_config());
    auto t = machine.begin();
    bool saw_detach = false;
    while (!machine.terminal()) {
      if (t.state == State::kDetach) {
        saw_detach = true;
        EXPECT_FALSE(t.discard_release) << to_string(failing);
        EXPECT_TRUE(t.returning) << to_string(failing);
      }
      const Event event = t.state == failing ? Event::kFailed : Event::kSucceeded;
      t = machine.dispatch(event, "test");
      ASSERT_TRUE(t.accepted) << to_string(t.state);
    }
    EXPECT_TRUE(saw_detach) << to_string(failing);
    EXPECT_EQ(t.result, Result::kReturnedToOriginal) << to_string(failing);
    EXPECT_FALSE(t.object_held) << to_string(failing);
    EXPECT_FALSE(t.product_displaced) << to_string(failing);
  }
}

TEST(DiscardTurnReplaceMachine, ADiscardThatReleasesWhereItStandsIsNotADiscard)
{
  TurnReplaceMachine machine(discard_config());
  auto t = machine.begin();
  while (!machine.terminal()) {
    if (t.state == State::kRelease || t.state == State::kDetach) {
      // The return failed too, so the product is released where it stands: not in the box.
      EXPECT_FALSE(t.discard_release);
    }
    const bool fail = t.state == State::kTurn || t.state == State::kReturnOver ||
      t.state == State::kReturnDescend;
    t = machine.dispatch(fail ? Event::kFailed : Event::kSucceeded, "test");
    ASSERT_TRUE(t.accepted) << to_string(t.state);
  }
  EXPECT_EQ(t.result, Result::kDisplacedReleased);
  EXPECT_FALSE(t.discard_release);
}

TEST(DiscardTurnReplaceMachine, ADiscardCleanEndReleasesTheReservationAsSucceeded)
{
  EXPECT_EQ(release_kind_for(Result::kDiscarded, true, true, false), ReleaseKind::kSucceeded);
  EXPECT_EQ(release_kind_for(Result::kDiscarded, false, false, false), ReleaseKind::kCanceled);
  EXPECT_EQ(release_kind_for(Result::kDiscarded, true, true, true), ReleaseKind::kFailedSafe);
}

// The never-left-held promise re-run with the discard surface.
TEST(DiscardTurnReplaceMachine, NoPersistentFailureInADiscardCycleEndsHeldExceptAFailedRelease)
{
  for (std::size_t failing = 0; failing < kSuccessPath.size(); ++failing) {
    for (const bool also_fail_return : {false, true}) {
      TurnReplaceMachine machine(discard_config());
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
