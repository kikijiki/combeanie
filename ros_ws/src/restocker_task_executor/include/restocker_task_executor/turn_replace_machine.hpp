// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace restocker_task_executor
{

// CMB-124 step 1: turn-and-replace. A tray product whose label faces away from the camera is
// picked with the shipped grasp and hold, lifted, carried a short way toward the robot, turned
// about its own vertical axis by at most kMaximumTurnPerCycleDeg, set down, released and left
// there for the normal observation path to re-track.
//
// This machine is pure policy: it owns the order of the legs, the failure ladder and the promise
// that a product is never left held. It issues one command at a time and the driver reports how
// that command ended. Every motion command is one plan-and-execute segment (the motion port's
// contract), so unlike RestockTaskMachine there are no separate plan and execute states.
inline constexpr double kMaximumTurnPerCycleDeg = 45.0;

enum class TurnReplaceState : std::uint8_t
{
  kIdle,
  // Selection, class, turn bound and the occupancy of the target spot, all before anything moves.
  kValidate,
  kReserve,
  kPreGrasp,
  kOpenForApproach,
  kApproach,
  kClose,
  kAttach,
  kLift,
  kForward,
  // Occupancy of the target spot against a fresh snapshot, with the product in the air.
  kRecheckSpot,
  kTurn,
  kDescend,
  // Failure ladder, held product: back over the original spot, down, then the common release.
  kReturnOver,
  kReturnDescend,
  kRelease,
  kDetach,
  kRetreat,
  kAwaitRetrack,
  kReleaseReservation,
  // Escape from a failed approach or close before the attach committed: open and back out.
  kOpenForEscape,
  kEscapeRetreat,
  kDone,
};

enum class TurnReplaceCommand : std::uint8_t
{
  kNone,
  kValidate,
  kReserve,
  kMoveFreeSpace,
  kMoveLinear,
  kOpenGripper,
  kCloseGripper,
  kAttachTransaction,
  kRecheckSpot,
  kDetachTransaction,
  kAwaitRetrack,
  kReleaseReservation,
};

enum class TurnReplaceEvent : std::uint8_t
{
  kSucceeded,
  // The step failed and nothing is claimed about the world beyond what the state implies.
  kFailed,
  // Validate or the spot re-check found the target spot unavailable. Never retried.
  kRefused,
  // The attachment saga could not prove which side of the mutation the world is on. Fail closed:
  // no further motion, the reservation stays, an operator is needed.
  kIndeterminate,
  kCancelRequested,
  // Staged cycles only, valid only at the pre-grasp: the planner found no IK branch that proves the
  // whole staged chain. Nothing moved; the cycle is declined rather than failed (CMB-117B).
  kDeclined,
};

// How the cycle ended. Exactly one is reported, together with held == false except for
// kHeldOperatorRequired.
enum class TurnReplaceResult : std::uint8_t
{
  kNone,
  // Turned and set down at the target spot.
  kTurnedAndReplaced,
  // As above, but the world state did not report the product at the new pose in time.
  kReplacedNotRetracked,
  // Refused before the arm moved: occupied or edge-limited spot, unsupported product, bad turn.
  kRefusedUnchanged,
  // Failed before the grasp committed; the product was not touched (or only touched by the jaws).
  kFailedUnchanged,
  // Failed after the grasp; the product was put back at its original pose.
  kReturnedToOriginal,
  // Failed after the grasp and could not be returned; released where it stood, pose reported.
  kDisplacedReleased,
  // The product could not be released. The one case that leaves it held; an operator is needed.
  kHeldOperatorRequired,
  kCanceled,
  // Staged cycle declined at the pre-grasp (no branch proves the carry and turn). Nothing moved.
  kDeclinedUnchanged,
  // CMB-126: the product was released in the fixed discard box and committed as scrapped. No
  // re-track is expected, so this never passes through kAwaitRetrack.
  kDiscarded,
};

[[nodiscard]] const char * to_string(TurnReplaceState state) noexcept;
[[nodiscard]] const char * to_string(TurnReplaceCommand command) noexcept;
[[nodiscard]] const char * to_string(TurnReplaceResult result) noexcept;

struct TurnReplaceConfig
{
  // Retries of one failed command before the ladder takes over. Gripper and attachment steps get
  // exactly this many; the release is retried because a held product is the one unacceptable end.
  std::size_t max_retries{1U};
  // CMB-117B staging: the held carry (kForward) and the turn (kTurn) are runs of straight legs, and the failure
  // ladder retraces the legs already made (kReturnOver, one straight leg per retraced leg) before the descent.
  bool staged{false};
  std::size_t carry_legs{3U};
  std::size_t turn_legs{4U};
  // CMB-126: the product is dropped in the fixed discard box. The clean end releases the
  // reservation as Succeeded and reports kDiscarded without waiting for a re-track.
  bool discard{false};
};

struct TurnReplaceTransition
{
  bool accepted{false};
  TurnReplaceState state{TurnReplaceState::kIdle};
  TurnReplaceCommand command{TurnReplaceCommand::kNone};
  TurnReplaceResult result{TurnReplaceResult::kNone};
  // The result that will be reported once the reservation is released (state kReleaseReservation).
  TurnReplaceResult pending_result{TurnReplaceResult::kNone};
  bool object_held{false};
  bool reservation_active{false};
  // The product has left its original pose or is being carried; false once it is back on the tray
  // at the original pose, or never moved.
  bool product_displaced{false};
  // True while the ladder is returning the product to its original pose.
  bool returning{false};
  // True only when the detach at this state releases the product at the discard box: a discard
  // cycle on its clean path, not one whose failure ladder returned it to the pad and not one
  // that gave up and releases where it stands. The node must send DISCARD only when this is true,
  // or a returned product is marked Removed while it physically stands on the pad.
  bool discard_release{false};
  std::size_t attempt{0U};
  // Staged cycles: the leg inside a run (kForward, kTurn, kReturnOver) and the length of that run.
  std::size_t leg{0U};
  std::size_t leg_count{0U};
  std::string detail;
};

// How a cycle's world-state reservation is released once the arm is clear (CMB-117B, pilot 3). A cycle that never grasped
// cancels it. A clean end, or a failure whose ladder brought the product fully back (nothing held, not displaced), is a
// free release that may end Succeeded (the CMB-124 release contract), leaving the robot Idle; a product left displaced
// or held, or any other end, is FailedSafe in a recoverable fault for an operator.
enum class ReleaseKind : std::uint8_t
{
  kCanceled,
  kSucceeded,
  kFailedSafe,
};

[[nodiscard]] ReleaseKind release_kind_for(
  TurnReplaceResult result, bool attach_applied, bool product_displaced, bool object_held) noexcept;

class TurnReplaceMachine
{
public:
  explicit TurnReplaceMachine(TurnReplaceConfig config = {});

  [[nodiscard]] TurnReplaceTransition begin();
  [[nodiscard]] TurnReplaceTransition dispatch(TurnReplaceEvent event, std::string detail = {});
  [[nodiscard]] TurnReplaceTransition status() const;
  [[nodiscard]] bool terminal() const noexcept {return state_ == TurnReplaceState::kDone;}

private:
  [[nodiscard]] TurnReplaceTransition enter(TurnReplaceState next, std::string detail = {});
  [[nodiscard]] TurnReplaceTransition on_success();
  [[nodiscard]] TurnReplaceTransition on_failure(std::string detail);
  [[nodiscard]] TurnReplaceTransition finish(TurnReplaceResult result, std::string detail);
  // Where the release leg ends once the jaws are open and the product detached.
  [[nodiscard]] TurnReplaceTransition after_release_success();
  [[nodiscard]] TurnReplaceTransition after_retreat();
  [[nodiscard]] TurnReplaceTransition snapshot(std::string detail) const;
  // The failure ladder after a failure or cancel while held over the tray.
  [[nodiscard]] TurnReplaceTransition begin_return(std::string detail);
  [[nodiscard]] std::size_t leg_count_for(TurnReplaceState state) const noexcept;
  [[nodiscard]] bool held_in_air() const noexcept;

  TurnReplaceConfig config_;
  TurnReplaceState state_{TurnReplaceState::kIdle};
  TurnReplaceResult result_{TurnReplaceResult::kNone};
  std::size_t attempt_{0U};
  std::size_t leg_{0U};
  // Held legs completed (the lift, the carry legs, the turn legs) and the legs the ladder retraces.
  std::size_t held_legs_{0U};
  std::size_t return_legs_{0U};
  bool object_held_{false};
  bool reservation_active_{false};
  bool product_displaced_{false};
  bool returning_{false};
  // A failure after the grasp that the ladder is handling; decides the terminal result.
  bool ladder_active_{false};
  bool cancel_requested_{false};
  bool retrack_after_release_{false};
  // The ladder gave up returning and releases where the product stands.
  bool displaced_release_{false};
  // The cancel/finish result to report once the reservation is released.
  TurnReplaceResult pending_result_{TurnReplaceResult::kNone};
  std::string pending_detail_;
};

}  // namespace restocker_task_executor
