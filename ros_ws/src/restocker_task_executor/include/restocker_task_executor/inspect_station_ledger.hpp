// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace restocker_task_executor
{
namespace inspect_station
{

// CMB-126's inspection sweep, pure and without ROS so the stop rules are table-testable.
//
// The station cycle looks at the product once after it is placed (turn 0), then repeats at most
// eight bounded turns of at most 45 degrees. It stops on a match, when the accumulated absolute
// turn reaches 360 degrees, or after the eighth step; a "not yet" verdict that carries no usable
// guidance still takes a full default step, otherwise the sweep could stall below the bound.
inline constexpr std::uint32_t kMaximumSteps = 8U;
inline constexpr double kMaximumAccumulatedTurnDeg = 360.0;
inline constexpr double kMaximumTurnPerStepDeg = 45.0;
inline constexpr double kTurnBoundEpsilonDeg = 1.0e-6;

// The station confirm viewpoint, solved directly (not through the tray framing solver): the eye
// stands `standoff_m` from the product centre at `elevation_rad` above the pad, on the robot
// (+y) side, with the pilot's upright look-at orientation. This is the pose that named the
// 0.122 m can in the live pilot: target (-1.10, -0.80, 0.811), eye (-1.10, -0.5573, 0.9873),
// quaternion xyzw (0, 0.891007, -0.45399, 0).
//
// The optical axes are, in the world/shelf frame:
//   +x = (-1, 0, 0)
//   +y = (0, sin(elevation), -cos(elevation))   image down
//   +z = (0, -cos(elevation), -sin(elevation))  boresight at the target
struct PadConfirmPose
{
  double eye_x{0.0};
  double eye_y{0.0};
  double eye_z{0.0};
  double qx{0.0};
  double qy{0.0};
  double qz{0.0};
  double qw{0.0};
};

[[nodiscard]] inline PadConfirmPose direct_pad_confirm_pose(
  const double target_x, const double target_y, const double target_z,
  const double standoff_m, const double elevation_rad) noexcept
{
  const double c = std::cos(elevation_rad);
  const double s = std::sin(elevation_rad);
  PadConfirmPose pose;
  pose.eye_x = target_x;
  pose.eye_y = target_y + standoff_m * c;
  pose.eye_z = target_z + standoff_m * s;
  // For this roll the matrix is R = [[-1,0,0],[0,s,-c],[0,-c,-s]], whose trace is -1: qw = 0,
  // qx = 0, qy = +sqrt((1+s)/2), qz = -sqrt((1-s)/2).
  pose.qx = 0.0;
  pose.qy = std::sqrt((1.0 + s) / 2.0);
  pose.qz = -std::sqrt((1.0 - s) / 2.0);
  pose.qw = 0.0;
  return pose;
}

// One world-state sample's contribution to the post-place gate: tracked, free, within
// `tolerance_m` of the pad centre in x/y, and within `z_tolerance_m` of the product centre's
// expected height on the pad. The settle duration is the node's state machine; this is the
// per-sample rule, pure and table-tested. The z check is the backstop for a pose hint that
// still carries the tray height (live: can x/y on the pad at z 0.631 instead of 0.811).
[[nodiscard]] inline bool pad_pose_good(
  const bool tracked, const bool free, const double x, const double y, const double z,
  const double pad_x, const double pad_y, const double expected_z, const double tolerance_m,
  const double z_tolerance_m) noexcept
{
  const double dx = x - pad_x;
  const double dy = y - pad_y;
  const double dz = z - expected_z;
  return tracked && free && dx * dx + dy * dy <= tolerance_m * tolerance_m &&
         dz * dz <= z_tolerance_m * z_tolerance_m;
}

// The pad confirm standoff by product height. At 36 degrees a 0.122 m can frames from 0.30 m; a
// 0.29 m large bottle's 1.2x crop is ~813 px of the 720 px frame there. 0.38 m brings that crop to
// ~642 px and leaves the 30 px margin, while the can keeps the pilot's proven 0.30 m pose. The
// threshold is the can/small-bottle boundary; tall products use the farther standoff.
[[nodiscard]] inline double pad_confirm_standoff_m(
  const double product_height_m, const double short_standoff_m,
  const double tall_standoff_m, const double tall_height_m) noexcept
{
  return product_height_m <= tall_height_m ? short_standoff_m : tall_standoff_m;
}

struct StepLedgerConfig
{
  std::uint32_t maximum_steps{kMaximumSteps};
  double maximum_accumulated_turn_deg{kMaximumAccumulatedTurnDeg};
  double maximum_turn_per_step_deg{kMaximumTurnPerStepDeg};
  // The sweep is one direction for all steps. The first look's suggestion selects it; a missing,
  // zero or non-finite first suggestion uses this default (+1 = positive product turn).
  int default_direction{1};
};

// One station look's identity verdict, normalized from the ObjectObservation identity fields:
//   IDENTITY_IDENTIFIED       -> kIdentified
//   IDENTITY_UNKNOWN_PRODUCT  -> kUnresolved (needs human / unknown; no further turn names it)
//   IDENTITY_NOT_ASSESSED     -> kPending    (the ladder said "not yet")
enum class ObservationVerdict : std::uint8_t
{
  kIdentified = 0,
  kPending = 1,
  kUnresolved = 2,
};

// Perception B1: the station duty publishes a pose hint (kind `station_placed_hint`) that moves
// the object to the pad, and a fresh verdict (kind `station_look`) from this look's identify
// result. Only the latter may end a look or count as a verdict; the hint's old tray identity must
// not. The pad gate reads the world-state snapshot, where the hint still applies.
inline constexpr char kStationPlacedHintKind[] = "station_placed_hint";
inline constexpr char kStationLookKind[] = "station_look";

[[nodiscard]] inline bool is_station_verdict(
  const std::vector<std::string> & identity_evidence_kinds) noexcept
{
  const bool has_look = std::find(
    identity_evidence_kinds.begin(), identity_evidence_kinds.end(), kStationLookKind) !=
    identity_evidence_kinds.end();
  const bool has_hint = std::find(
    identity_evidence_kinds.begin(), identity_evidence_kinds.end(), kStationPlacedHintKind) !=
    identity_evidence_kinds.end();
  return has_look && !has_hint;
}

// The verdict once the observation is known to carry `station_look`. Split out from the ROS
// message so the hint/verdict distinction and the SKU rule are table-tested.
[[nodiscard]] inline ObservationVerdict station_observation_verdict(
  const bool has_station_look, const bool has_sku, const std::string & sku,
  const bool identity_identified, const bool identity_unknown_product) noexcept
{
  if (!has_station_look) {
    return ObservationVerdict::kPending;
  }
  if (identity_identified && has_sku && !sku.empty()) {
    return ObservationVerdict::kIdentified;
  }
  if (identity_unknown_product || identity_identified) {
    // A malformed identified verdict (no SKU) is no match, not a reason to keep turning.
    return ObservationVerdict::kUnresolved;
  }
  return ObservationVerdict::kPending;
}

// CMB-126 B7: the campaign's pre-transfer refresh is released only by a station look's own answer
// newer than the refresh request. A placed-pose hint is newer and carries no verdict; it must not
// release the transfer. The SKU is not required: the refresh is a pose proof, and the product was
// already named by the match.
[[nodiscard]] inline bool refresh_verdict_released(
  const std::int64_t stamp_ns, const std::int64_t since_ns,
  const std::vector<std::string> & identity_evidence_kinds) noexcept
{
  return stamp_ns > since_ns && is_station_verdict(identity_evidence_kinds);
}

// CMB-126 B10: the refresh wait must cover a station confirm move + a loaded look. The verdict is
// accepted only while the wait's deadline has not passed; a verdict that arrives after it is
// reported as late (the campaign blocks rather than sending a stale pin). The default deadline is
// 120 s, not the old 45 s.
[[nodiscard]] inline bool refresh_verdict_accepted(
  const std::int64_t stamp_ns, const std::int64_t since_ns, const double elapsed_s,
  const double timeout_s, const std::vector<std::string> & identity_evidence_kinds) noexcept
{
  return elapsed_s <= timeout_s &&
         refresh_verdict_released(stamp_ns, since_ns, identity_evidence_kinds);
}

// CMB-126 B9: a station turn may be retried only when it proved the product unchanged
// (OUTCOME_REFUSED_UNCHANGED / OUTCOME_FAILED_UNCHANGED), nothing is held, no reservation is
// stranded, and the bounded retry budget is not spent. A held or displaced product is never
// retried.
[[nodiscard]] inline bool turn_retry_allowed(
  const bool unchanged_failure, const bool object_held, const bool reservation_active,
  const std::uint32_t retries_used, const std::uint32_t max_retries) noexcept
{
  return unchanged_failure && !object_held && !reservation_active &&
         retries_used < max_retries;
}

// CMB-126 B12: a place may be retried once only when it ended REPLACED_NOT_RETRACKED and the pad
// gate then failed (the world state never put the product on the pad). A held product, an active
// reservation, a good gate, or an exhausted budget is never retried.
[[nodiscard]] inline bool place_retry_allowed(
  const bool replaced_not_retracked, const bool pad_gate_failed, const bool object_held,
  const bool reservation_active, const std::uint32_t retries_used,
  const std::uint32_t max_retries) noexcept
{
  return replaced_not_retracked && pad_gate_failed && !object_held && !reservation_active &&
         retries_used < max_retries;
}

// What the ledger says to do after recording a verdict. kContinue means take another step;
// kExhausted means stop turning with no match (the product is still on the station).
enum class LedgerAction : std::uint8_t
{
  kContinue = 0,
  kMatch = 1,
  kExhausted = 2,
  kAbort = 3,
};

// The action's result outcomes, expressed independently of the ROS message so the mapping is
// testable without generated code.
enum class FinalOutcome : std::uint8_t
{
  kMatch = 0,
  kExhausted = 1,
  kDiscarded = 2,
  kAborted = 3,
};

// The one mapping from a terminal ledger action to the action's result outcome. A stopped sweep
// that was discarded in the box is DISCARDED; a stopped sweep whose product stayed on the station
// is EXHAUSTED; an abort is ABORTED.
[[nodiscard]] constexpr FinalOutcome resolve_outcome(
  const LedgerAction action, const bool discarded) noexcept
{
  switch (action) {
    case LedgerAction::kMatch:
      return FinalOutcome::kMatch;
    case LedgerAction::kExhausted:
      return discarded ? FinalOutcome::kDiscarded : FinalOutcome::kExhausted;
    case LedgerAction::kAbort:
    case LedgerAction::kContinue:
    default:
      return FinalOutcome::kAborted;
  }
}

class StepLedger
{
public:
  explicit StepLedger(const StepLedgerConfig & config = {})
  : config_(config)
  {
  }

  // Whether another turn fits inside both bounds: at most maximum_steps turns taken and the
  // absolute net sweep still below 360 degrees.
  [[nodiscard]] bool can_turn() const noexcept
  {
    return steps_ < config_.maximum_steps &&
           std::abs(net_turn_deg_) + kTurnBoundEpsilonDeg <
           config_.maximum_accumulated_turn_deg;
  }

  // The turn for the next look, or nullopt when the bound is already reached.
  //
  // The sweep is one direction for all eight steps. The first call selects that direction from the
  // first look's suggestion (`camera_azimuth_delta_deg` is the tray pipeline's camera offset, the
  // opposite sign of the product turn); later suggestions are ignored for the direction. Every
  // step is exactly the per-step bound (45 degrees by default), so a missing, zero or non-finite
  // first suggestion uses `default_direction` and the sweep still covers 360 degrees net. The
  // step-count and net-degree caps still apply.
  [[nodiscard]] std::optional<double> next_turn_deg(
    const std::optional<double> camera_azimuth_delta_deg)
  {
    if (!can_turn()) {
      return std::nullopt;
    }
    if (direction_ == 0) {
      if (!camera_azimuth_delta_deg || !std::isfinite(*camera_azimuth_delta_deg) ||
        *camera_azimuth_delta_deg == 0.0)
      {
        direction_ = config_.default_direction < 0 ? -1 : 1;
      } else {
        direction_ = *camera_azimuth_delta_deg < 0.0 ? 1 : -1;
      }
    }
    return static_cast<double>(direction_) * config_.maximum_turn_per_step_deg;
  }

  // Record one look's verdict and say what follows. A pending verdict after the last allowed step
  // is EXHAUSTED, not a request for a ninth turn.
  [[nodiscard]] LedgerAction record(const ObservationVerdict verdict) noexcept
  {
    switch (verdict) {
      case ObservationVerdict::kIdentified:
        return LedgerAction::kMatch;
      case ObservationVerdict::kUnresolved:
        return LedgerAction::kExhausted;
      case ObservationVerdict::kPending:
      default:
        ++pending_views_;
        return can_turn() ? LedgerAction::kContinue : LedgerAction::kExhausted;
    }
  }

  // Note one executed turn. The sweep is one direction, so the net is the signed sum; the exposed
  // accumulated value is its magnitude (8 x 45 = 360), not the sum of absolute turns.
  void note_turn(const double executed_turn_deg) noexcept
  {
    ++steps_;
    net_turn_deg_ += executed_turn_deg;
  }

  [[nodiscard]] std::uint32_t steps() const noexcept {return steps_;}
  [[nodiscard]] double accumulated_turn_deg() const noexcept {return std::abs(net_turn_deg_);}
  [[nodiscard]] int sweep_direction() const noexcept {return direction_;}
  [[nodiscard]] std::uint32_t pending_views() const noexcept {return pending_views_;}
  [[nodiscard]] const StepLedgerConfig & config() const noexcept {return config_;}

private:
  StepLedgerConfig config_;
  std::uint32_t steps_{0U};
  double net_turn_deg_{0.0};
  int direction_{0};
  std::uint32_t pending_views_{0U};
};

}  // namespace inspect_station
}  // namespace restocker_task_executor
