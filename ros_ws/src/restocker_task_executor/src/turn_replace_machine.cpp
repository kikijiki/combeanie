// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#include "restocker_task_executor/turn_replace_machine.hpp"

#include <utility>

namespace restocker_task_executor
{

namespace
{

using State = TurnReplaceState;
using Command = TurnReplaceCommand;

[[nodiscard]] Command command_for(State state, bool staged) noexcept
{
  if (staged && (state == State::kTurn || state == State::kReturnOver)) {
    return Command::kMoveLinear;
  }
  switch (state) {
    case State::kValidate: return Command::kValidate;
    case State::kReserve: return Command::kReserve;
    case State::kPreGrasp:
    case State::kTurn:
    case State::kReturnOver:
      return Command::kMoveFreeSpace;
    case State::kApproach:
    case State::kLift:
    case State::kForward:
    case State::kDescend:
    case State::kReturnDescend:
    case State::kRetreat:
    case State::kEscapeRetreat:
      return Command::kMoveLinear;
    case State::kOpenForApproach:
    case State::kRelease:
    case State::kOpenForEscape:
      return Command::kOpenGripper;
    case State::kClose: return Command::kCloseGripper;
    case State::kAttach: return Command::kAttachTransaction;
    case State::kRecheckSpot: return Command::kRecheckSpot;
    case State::kDetach: return Command::kDetachTransaction;
    case State::kAwaitRetrack: return Command::kAwaitRetrack;
    case State::kReleaseReservation: return Command::kReleaseReservation;
    case State::kIdle:
    case State::kDone:
      return Command::kNone;
  }
  return Command::kNone;
}

}  // namespace

const char * to_string(TurnReplaceState state) noexcept
{
  switch (state) {
    case State::kIdle: return "idle";
    case State::kValidate: return "validate";
    case State::kReserve: return "reserve";
    case State::kPreGrasp: return "pre_grasp";
    case State::kOpenForApproach: return "open_for_approach";
    case State::kApproach: return "approach";
    case State::kClose: return "close";
    case State::kAttach: return "attach";
    case State::kLift: return "lift";
    case State::kForward: return "forward";
    case State::kRecheckSpot: return "recheck_spot";
    case State::kTurn: return "turn";
    case State::kDescend: return "descend";
    case State::kReturnOver: return "return_over";
    case State::kReturnDescend: return "return_descend";
    case State::kRelease: return "release";
    case State::kDetach: return "detach";
    case State::kRetreat: return "retreat";
    case State::kAwaitRetrack: return "await_retrack";
    case State::kReleaseReservation: return "release_reservation";
    case State::kOpenForEscape: return "open_for_escape";
    case State::kEscapeRetreat: return "escape_retreat";
    case State::kDone: return "done";
  }
  return "unknown";
}

const char * to_string(TurnReplaceCommand command) noexcept
{
  switch (command) {
    case Command::kNone: return "none";
    case Command::kValidate: return "validate";
    case Command::kReserve: return "reserve";
    case Command::kMoveFreeSpace: return "move_free_space";
    case Command::kMoveLinear: return "move_linear";
    case Command::kOpenGripper: return "open_gripper";
    case Command::kCloseGripper: return "close_gripper";
    case Command::kAttachTransaction: return "attach_transaction";
    case Command::kRecheckSpot: return "recheck_spot";
    case Command::kDetachTransaction: return "detach_transaction";
    case Command::kAwaitRetrack: return "await_retrack";
    case Command::kReleaseReservation: return "release_reservation";
  }
  return "unknown";
}

const char * to_string(TurnReplaceResult result) noexcept
{
  switch (result) {
    case TurnReplaceResult::kNone: return "none";
    case TurnReplaceResult::kTurnedAndReplaced: return "turned_and_replaced";
    case TurnReplaceResult::kReplacedNotRetracked: return "replaced_not_retracked";
    case TurnReplaceResult::kRefusedUnchanged: return "refused_unchanged";
    case TurnReplaceResult::kFailedUnchanged: return "failed_unchanged";
    case TurnReplaceResult::kReturnedToOriginal: return "returned_to_original";
    case TurnReplaceResult::kDisplacedReleased: return "displaced_released";
    case TurnReplaceResult::kHeldOperatorRequired: return "held_operator_required";
    case TurnReplaceResult::kCanceled: return "canceled";
    case TurnReplaceResult::kDeclinedUnchanged: return "declined_unchanged";
    case TurnReplaceResult::kDiscarded: return "discarded";
  }
  return "unknown";
}

ReleaseKind release_kind_for(
  const TurnReplaceResult result, const bool attach_applied, const bool product_displaced,
  const bool object_held) noexcept
{
  if (!attach_applied) {
    return ReleaseKind::kCanceled;
  }
  if ((result == TurnReplaceResult::kTurnedAndReplaced ||
    result == TurnReplaceResult::kDiscarded) && !object_held)
  {
    return ReleaseKind::kSucceeded;
  }
  if (result == TurnReplaceResult::kReturnedToOriginal && !product_displaced && !object_held) {
    return ReleaseKind::kSucceeded;
  }
  return ReleaseKind::kFailedSafe;
}

TurnReplaceMachine::TurnReplaceMachine(TurnReplaceConfig config)
: config_(config) {}

TurnReplaceTransition TurnReplaceMachine::snapshot(std::string detail) const
{
  TurnReplaceTransition t;
  t.accepted = true;
  t.state = state_;
  t.command = command_for(state_, config_.staged);
  t.leg = leg_;
  t.leg_count = leg_count_for(state_);
  t.result = result_;
  t.pending_result = pending_result_;
  t.object_held = object_held_;
  t.reservation_active = reservation_active_;
  t.product_displaced = product_displaced_;
  t.returning = returning_;
  // The discard disposition belongs only to the clean box release. A return ladder (returning_)
  // or a ladder that gave up and releases where it stands (displaced_release_) must not scrap a
  // product that is not in the box.
  t.discard_release = config_.discard && !ladder_active_ && !displaced_release_;
  t.attempt = attempt_;
  t.detail = std::move(detail);
  return t;
}

std::size_t TurnReplaceMachine::leg_count_for(State state) const noexcept
{
  if (!config_.staged) {return 0U;}
  switch (state) {
    case State::kForward: return config_.carry_legs;
    case State::kTurn: return config_.turn_legs;
    case State::kReturnOver: return return_legs_;
    default: return 0U;
  }
}

TurnReplaceTransition TurnReplaceMachine::begin_return(std::string detail)
{
  ladder_active_ = true;
  returning_ = true;
  if (!config_.staged) {
    return enter(State::kReturnOver, std::move(detail));
  }
  // Back to the lift pose one leg at a time (the lift itself is undone by the descent), then down.
  return_legs_ = held_legs_ > 0U ? held_legs_ - 1U : 0U;
  return enter(return_legs_ > 0U ? State::kReturnOver : State::kReturnDescend, std::move(detail));
}

TurnReplaceTransition TurnReplaceMachine::status() const
{
  return snapshot({});
}

bool TurnReplaceMachine::held_in_air() const noexcept
{
  return object_held_;
}

TurnReplaceTransition TurnReplaceMachine::enter(State next, std::string detail)
{
  state_ = next;
  attempt_ = 0U;
  leg_ = 0U;
  return snapshot(std::move(detail));
}

TurnReplaceTransition TurnReplaceMachine::begin()
{
  if (state_ != State::kIdle) {
    auto t = snapshot("begin is only valid from idle");
    t.accepted = false;
    return t;
  }
  return enter(State::kValidate);
}

TurnReplaceTransition TurnReplaceMachine::finish(TurnReplaceResult result, std::string detail)
{
  if (cancel_requested_ && result == TurnReplaceResult::kFailedUnchanged) {
    result = TurnReplaceResult::kCanceled;
  }
  // The one place a reservation is released: a terminal result is reported only after it, or
  // after the release was tried and said so.
  if (reservation_active_ && state_ != State::kReleaseReservation && !object_held_) {
    pending_result_ = result;
    pending_detail_ = std::move(detail);
    return enter(State::kReleaseReservation, "release the reservation before reporting");
  }
  result_ = result;
  return enter(State::kDone, std::move(detail));
}

TurnReplaceTransition TurnReplaceMachine::after_release_success()
{
  // The jaws are open, the weld is gone, the product stands free. Every path then backs the arm
  // out; the terminal result is chosen when that retreat ends.
  return enter(State::kRetreat);
}

TurnReplaceTransition TurnReplaceMachine::after_retreat()
{
  // The product is down and the arm is out. The ladder paths report their own result; the
  // success path releases the reservation and then waits for the re-tracking.
  if (displaced_release_) {
    return finish(TurnReplaceResult::kDisplacedReleased, pending_detail_);
  }
  if (returning_ || ladder_active_) {
    return finish(TurnReplaceResult::kReturnedToOriginal, pending_detail_);
  }
  if (config_.discard) {
    // A bin is not observed and holds no pose the world state reports: nothing to re-track.
    return finish(TurnReplaceResult::kDiscarded, pending_detail_);
  }
  retrack_after_release_ = true;
  return finish(TurnReplaceResult::kTurnedAndReplaced, pending_detail_);
}

TurnReplaceTransition TurnReplaceMachine::on_failure(std::string detail)
{
  // Retries first, for every command except the validation and the reservation release, which
  // report once.
  const bool retryable = state_ != State::kValidate && state_ != State::kReleaseReservation &&
    state_ != State::kRecheckSpot;
  if (retryable && attempt_ < config_.max_retries) {
    ++attempt_;
    return snapshot("retry after: " + detail);
  }
  switch (state_) {
    case State::kValidate:
      return finish(TurnReplaceResult::kRefusedUnchanged, std::move(detail));
    case State::kReserve:
    case State::kPreGrasp:
    case State::kOpenForApproach:
      return finish(TurnReplaceResult::kFailedUnchanged, std::move(detail));
    case State::kApproach:
      // The jaws are open beside the product: back out along the approach.
      pending_detail_ = detail;
      return enter(State::kEscapeRetreat, "approach failed: " + detail);
    case State::kClose:
    case State::kAttach:
      // Closed on a product that is not held: open first, then back out.
      pending_detail_ = detail;
      return enter(State::kOpenForEscape, "grasp failed: " + detail);
    case State::kLift:
    case State::kForward:
    case State::kRecheckSpot:
    case State::kTurn:
    case State::kDescend:
      // Held and over the tray: put it back where it came from.
      pending_detail_ = detail;
      return begin_return("failed while held (" + detail + "): returning to the original pose");
    case State::kReturnOver:
    case State::kReturnDescend:
      // The way back failed too. Set the product down where it is; the lift is at most a few
      // centimetres, so the drop is that high.
      returning_ = false;
      displaced_release_ = true;
      return enter(State::kRelease, "return failed (" + detail + "): releasing in place");
    case State::kRelease:
    case State::kDetach:
      // The only end that leaves the product held.
      return finish(TurnReplaceResult::kHeldOperatorRequired, "release failed: " + detail);
    case State::kRetreat:
      // The product is down. The arm is where it is; report it and finish the reservation.
      pending_detail_ = "retreat failed: " + detail;
      return after_retreat();
    case State::kEscapeRetreat:
    case State::kOpenForEscape:
      return finish(TurnReplaceResult::kFailedUnchanged, "escape failed: " + detail);
    case State::kAwaitRetrack:
      return finish(TurnReplaceResult::kReplacedNotRetracked, "retrack not observed: " + detail);
    case State::kReleaseReservation:
      result_ = pending_result_;
      retrack_after_release_ = false;
      reservation_active_ = true;  // reported: it could not be released
      return enter(State::kDone, pending_detail_ + "; reservation release failed: " + detail);
    case State::kIdle:
    case State::kDone:
      break;
  }
  auto t = snapshot("failure in a state that has no command");
  t.accepted = false;
  return t;
}

TurnReplaceTransition TurnReplaceMachine::on_success()
{
  switch (state_) {
    case State::kValidate:
      return enter(State::kReserve);
    case State::kReserve:
      reservation_active_ = true;
      return enter(State::kPreGrasp);
    case State::kPreGrasp:
      return enter(State::kOpenForApproach);
    case State::kOpenForApproach:
      return enter(State::kApproach);
    case State::kApproach:
      return enter(State::kClose);
    case State::kClose:
      return enter(State::kAttach);
    case State::kAttach:
      object_held_ = true;
      return enter(State::kLift);
    case State::kLift:
      product_displaced_ = true;
      held_legs_ = 1U;
      return enter(State::kForward);
    case State::kForward:
      if (config_.staged) {
        ++held_legs_;
        if (++leg_ < config_.carry_legs) {
          attempt_ = 0U;
          return snapshot("next carry leg");
        }
      }
      return enter(State::kRecheckSpot);
    case State::kRecheckSpot:
      return enter(config_.staged && config_.turn_legs == 0U ? State::kDescend : State::kTurn);
    case State::kTurn:
      if (config_.staged) {
        ++held_legs_;
        if (++leg_ < config_.turn_legs) {
          attempt_ = 0U;
          return snapshot("next turn leg");
        }
      }
      return enter(State::kDescend);
    case State::kDescend:
      return enter(State::kRelease);
    case State::kReturnOver:
      if (config_.staged && ++leg_ < return_legs_) {
        attempt_ = 0U;
        return snapshot("next return leg");
      }
      return enter(State::kReturnDescend);
    case State::kReturnDescend:
      product_displaced_ = false;
      return enter(State::kRelease);
    case State::kRelease:
      return enter(State::kDetach);
    case State::kDetach:
      object_held_ = false;
      return after_release_success();
    case State::kRetreat:
      pending_detail_ = "arm retreated";
      return after_retreat();
    case State::kAwaitRetrack:
      result_ = TurnReplaceResult::kTurnedAndReplaced;
      return enter(State::kDone, "product re-tracked at its new pose");
    case State::kOpenForEscape:
      return enter(State::kEscapeRetreat);
    case State::kEscapeRetreat:
      return finish(TurnReplaceResult::kFailedUnchanged, pending_detail_);
    case State::kReleaseReservation:
      reservation_active_ = false;
      if (retrack_after_release_) {
        // The world state holds a reserved product's pose until the reservation is released, so
        // the re-tracking can only be observed now.
        return enter(State::kAwaitRetrack, "reservation released; waiting for the product to be re-tracked");
      }
      result_ = pending_result_;
      return enter(State::kDone, pending_detail_);
    case State::kIdle:
    case State::kDone:
      break;
  }
  auto t = snapshot("success reported in a state that has no command");
  t.accepted = false;
  return t;
}

TurnReplaceTransition TurnReplaceMachine::dispatch(TurnReplaceEvent event, std::string detail)
{
  if (state_ == State::kIdle || state_ == State::kDone) {
    auto t = snapshot("event after the machine stopped");
    t.accepted = false;
    return t;
  }
  switch (event) {
    case TurnReplaceEvent::kSucceeded:
      return on_success();
    case TurnReplaceEvent::kFailed:
      return on_failure(std::move(detail));
    case TurnReplaceEvent::kRefused:
      if (state_ == State::kValidate) {
        return finish(TurnReplaceResult::kRefusedUnchanged, std::move(detail));
      }
      if (state_ == State::kRecheckSpot) {
        return on_failure(std::move(detail));
      }
      {
        auto t = snapshot("refusal is only valid for validation and the spot re-check");
        t.accepted = false;
        return t;
      }
    case TurnReplaceEvent::kDeclined:
      if (config_.staged && state_ == State::kPreGrasp) {
        return finish(TurnReplaceResult::kDeclinedUnchanged, std::move(detail));
      }
      {
        auto t = snapshot("a decline is only valid at the pre-grasp of a staged cycle");
        t.accepted = false;
        return t;
      }
    case TurnReplaceEvent::kIndeterminate:
      // Fail closed and stop commanding: the reservation stays and an operator reconciles.
      result_ = TurnReplaceResult::kHeldOperatorRequired;
      return enter(State::kDone, "indeterminate " + std::string(to_string(state_)) + ": " + detail);
    case TurnReplaceEvent::kCancelRequested:
      cancel_requested_ = true;
      switch (state_) {
        case State::kValidate:
        case State::kReserve:
          return finish(TurnReplaceResult::kCanceled, "canceled before anything moved");
        case State::kPreGrasp:
        case State::kOpenForApproach:
          return finish(TurnReplaceResult::kCanceled, "canceled before the grasp");
        case State::kApproach:
          return enter(State::kEscapeRetreat, "canceled at the approach");
        case State::kClose:
        case State::kAttach:
          return enter(State::kOpenForEscape, "canceled at the grasp");
        case State::kLift:
        case State::kForward:
        case State::kRecheckSpot:
        case State::kTurn:
        case State::kDescend:
          return begin_return("canceled while held: returning to the original pose");
        default:
          // Release, detach, retreat and the ladder legs already end in a safe state.
          return snapshot("cancel noted; the current leg ends in a safe state");
      }
  }
  auto t = snapshot("unknown event");
  t.accepted = false;
  return t;
}

}  // namespace restocker_task_executor
