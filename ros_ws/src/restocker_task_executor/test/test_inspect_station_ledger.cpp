// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

// CMB-126: the station sweep's stop rules, pinned without ROS. The action server itself only
// executes what this ledger decides, so these are the eight-step, 360-degree, clamp and outcome
// mapping contracts.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

#include "restocker_task_executor/inspect_station_ledger.hpp"

namespace inspect = restocker_task_executor::inspect_station;

namespace
{

[[nodiscard]] inspect::StepLedgerConfig wide_steps_config()
{
  inspect::StepLedgerConfig config;
  config.maximum_steps = 100U;  // the 360-degree bound alone decides
  return config;
}

}  // namespace

TEST(InspectStationLedger, FirstLookCanMatchWithoutATurn)
{
  inspect::StepLedger ledger;
  EXPECT_EQ(ledger.record(inspect::ObservationVerdict::kIdentified), inspect::LedgerAction::kMatch);
  EXPECT_EQ(ledger.steps(), 0U);
  EXPECT_EQ(ledger.pending_views(), 0U);
  EXPECT_DOUBLE_EQ(ledger.accumulated_turn_deg(), 0.0);
}

TEST(InspectStationLedger, EightPendingStepsExhaustTheSweep)
{
  inspect::StepLedger ledger(wide_steps_config());
  for (std::uint32_t step = 0U; step < 8U; ++step) {
    const auto turn = ledger.next_turn_deg(std::nullopt);
    ASSERT_TRUE(turn.has_value());
    ledger.note_turn(*turn);
    const inspect::LedgerAction action = ledger.record(inspect::ObservationVerdict::kPending);
    if (step < 7U) {
      EXPECT_EQ(action, inspect::LedgerAction::kContinue) << "step " << step;
    } else {
      EXPECT_EQ(action, inspect::LedgerAction::kExhausted) << "step " << step;
    }
  }
  EXPECT_EQ(ledger.steps(), 8U);
  EXPECT_EQ(ledger.pending_views(), 8U);
  EXPECT_FALSE(ledger.next_turn_deg(std::nullopt).has_value());
}

TEST(InspectStationLedger, TheStepBoundAloneStopsAnEighthOfAFullTurn)
{
  inspect::StepLedgerConfig config;
  config.maximum_steps = 3U;
  config.maximum_accumulated_turn_deg = 3600.0;
  inspect::StepLedger ledger(config);
  for (std::uint32_t step = 0U; step < 3U; ++step) {
    const auto turn = ledger.next_turn_deg(std::nullopt);
    ASSERT_TRUE(turn.has_value());
    ledger.note_turn(*turn);
    const inspect::LedgerAction action = ledger.record(inspect::ObservationVerdict::kPending);
    EXPECT_EQ(action, step < 2U ? inspect::LedgerAction::kContinue :
      inspect::LedgerAction::kExhausted);
  }
  EXPECT_FALSE(ledger.can_turn());
}

TEST(InspectStationLedger, ThreeHundredAndSixtyDegreesStopTheSweep)
{
  inspect::StepLedger ledger(wide_steps_config());
  for (std::uint32_t step = 0U; step < 8U; ++step) {
    const auto turn = ledger.next_turn_deg(std::nullopt);
    ASSERT_TRUE(turn.has_value());
    EXPECT_DOUBLE_EQ(*turn, 45.0);
    ledger.note_turn(*turn);
    const inspect::LedgerAction action = ledger.record(inspect::ObservationVerdict::kPending);
    if (step < 7U) {
      EXPECT_EQ(action, inspect::LedgerAction::kContinue) << "step " << step;
    } else {
      EXPECT_EQ(action, inspect::LedgerAction::kExhausted) << "step " << step;
    }
  }
  EXPECT_DOUBLE_EQ(ledger.accumulated_turn_deg(), 360.0);
  EXPECT_FALSE(ledger.can_turn());
  EXPECT_FALSE(ledger.next_turn_deg(std::nullopt).has_value());
}

TEST(InspectStationLedger, TheBoundIgnoresTheDirectionOfTheTurn)
{
  inspect::StepLedger ledger(wide_steps_config());
  for (std::uint32_t step = 0U; step < 8U; ++step) {
    ledger.note_turn(-45.0);
    (void)ledger.record(inspect::ObservationVerdict::kPending);
  }
  EXPECT_DOUBLE_EQ(ledger.accumulated_turn_deg(), 360.0);
  EXPECT_FALSE(ledger.can_turn());
}

TEST(InspectStationLedger, TheFirstSuggestionSelectsTheSweepDirection)
{
  // First camera delta negative = first product suggestion positive: the whole sweep is +45.
  inspect::StepLedger positive;
  const auto first_positive = positive.next_turn_deg(-22.5);
  ASSERT_TRUE(first_positive.has_value());
  EXPECT_DOUBLE_EQ(*first_positive, 45.0);
  const auto later_negative = positive.next_turn_deg(22.5);
  ASSERT_TRUE(later_negative.has_value());
  EXPECT_DOUBLE_EQ(*later_negative, 45.0);
  EXPECT_EQ(positive.sweep_direction(), 1);

  // First camera delta positive = first product suggestion negative: the whole sweep is -45.
  inspect::StepLedger negative;
  const auto first_negative = negative.next_turn_deg(22.5);
  ASSERT_TRUE(first_negative.has_value());
  EXPECT_DOUBLE_EQ(*first_negative, -45.0);
  const auto later_positive = negative.next_turn_deg(-22.5);
  ASSERT_TRUE(later_positive.has_value());
  EXPECT_DOUBLE_EQ(*later_positive, -45.0);
  EXPECT_EQ(negative.sweep_direction(), -1);

  // The magnitude of the first suggestion never shrinks the step.
  inspect::StepLedger registered;
  const auto moderate = registered.next_turn_deg(-30.0);
  ASSERT_TRUE(moderate.has_value());
  EXPECT_DOUBLE_EQ(*moderate, 45.0);
}

TEST(InspectStationLedger, MissingZeroOrNonFiniteFirstGuidanceDefaultsPositive)
{
  for (const auto first : {std::optional<double>(), std::optional<double>(0.0),
      std::optional<double>(std::numeric_limits<double>::quiet_NaN())})
  {
    inspect::StepLedger ledger;
    const auto turn = ledger.next_turn_deg(first);
    ASSERT_TRUE(turn.has_value());
    EXPECT_DOUBLE_EQ(*turn, 45.0);
    EXPECT_EQ(ledger.sweep_direction(), 1);
  }

  inspect::StepLedgerConfig negative_default;
  negative_default.default_direction = -1;
  inspect::StepLedger default_negative(negative_default);
  const auto turn = default_negative.next_turn_deg(std::nullopt);
  ASSERT_TRUE(turn.has_value());
  EXPECT_DOUBLE_EQ(*turn, -45.0);
}

TEST(InspectStationLedger, EightStepsAlwaysCoverThreeHundredSixtyDegreesNet)
{
  // The live sweep suggestions (product degrees) that used to yield 299.28 degrees:
  // 45, 45, 45, 45, 26, 22.5, -25.8, -45. The camera delta is their negation. The first
  // suggestion is positive, so every step is +45 and the mixed later signs are ignored.
  const double camera_deltas[] = {-45.0, -45.0, -45.0, -45.0, -26.0, -22.5, 25.8, 45.0};
  inspect::StepLedger ledger;
  for (const double delta : camera_deltas) {
    const auto turn = ledger.next_turn_deg(delta);
    ASSERT_TRUE(turn.has_value());
    EXPECT_DOUBLE_EQ(*turn, 45.0);
    ledger.note_turn(*turn);
    (void)ledger.record(inspect::ObservationVerdict::kPending);
  }
  EXPECT_DOUBLE_EQ(ledger.accumulated_turn_deg(), 360.0);
  EXPECT_FALSE(ledger.can_turn());

  // A negative first suggestion sweeps -45 every step; the net magnitude is still 360.
  const double negative_deltas[] = {45.0, 45.0, 26.0, 22.5, -25.8, -45.0, 45.0, 45.0};
  inspect::StepLedger negative;
  for (const double delta : negative_deltas) {
    const auto turn = negative.next_turn_deg(delta);
    ASSERT_TRUE(turn.has_value());
    EXPECT_DOUBLE_EQ(*turn, -45.0);
    negative.note_turn(*turn);
    (void)negative.record(inspect::ObservationVerdict::kPending);
  }
  EXPECT_DOUBLE_EQ(negative.accumulated_turn_deg(), 360.0);
  EXPECT_FALSE(negative.can_turn());
}

TEST(InspectStationLedger, UnresolvedEndsTheSweepWithoutFurtherTurns)
{
  inspect::StepLedger ledger;
  EXPECT_EQ(
    ledger.record(inspect::ObservationVerdict::kUnresolved),
    inspect::LedgerAction::kExhausted);
  EXPECT_EQ(ledger.steps(), 0U);
  EXPECT_EQ(ledger.pending_views(), 0U);
}

TEST(InspectStationLedger, PendingAfterTheLastAllowedStepIsExhausted)
{
  inspect::StepLedgerConfig config;
  config.maximum_steps = 1U;
  inspect::StepLedger ledger(config);
  const auto turn = ledger.next_turn_deg(std::nullopt);
  ASSERT_TRUE(turn.has_value());
  ledger.note_turn(*turn);
  EXPECT_EQ(
    ledger.record(inspect::ObservationVerdict::kPending),
    inspect::LedgerAction::kExhausted);
}

TEST(InspectStationLedger, TerminalActionsMapToTheActionResultSet)
{
  EXPECT_EQ(inspect::resolve_outcome(inspect::LedgerAction::kMatch, false),
    inspect::FinalOutcome::kMatch);
  EXPECT_EQ(inspect::resolve_outcome(inspect::LedgerAction::kExhausted, false),
    inspect::FinalOutcome::kExhausted);
  EXPECT_EQ(inspect::resolve_outcome(inspect::LedgerAction::kExhausted, true),
    inspect::FinalOutcome::kDiscarded);
  EXPECT_EQ(inspect::resolve_outcome(inspect::LedgerAction::kAbort, false),
    inspect::FinalOutcome::kAborted);
  EXPECT_EQ(inspect::resolve_outcome(inspect::LedgerAction::kAbort, true),
    inspect::FinalOutcome::kAborted);
}

TEST(InspectStationLedger, ARefreshVerdictAfter45sButBefore120sIsAccepted)
{
  constexpr std::int64_t kSince = 100;
  // The live B10 verdict landed at ~58 s under load; the 120 s deadline accepts it.
  EXPECT_TRUE(inspect::refresh_verdict_accepted(
    200, kSince, 58.0, 120.0, {"station_look"}));
  // The old 45 s deadline would have suppressed the same verdict.
  EXPECT_FALSE(inspect::refresh_verdict_accepted(
    200, kSince, 58.0, 45.0, {"station_look"}));
  // A verdict after the new deadline is not accepted (the campaign blocks and logs it as late).
  EXPECT_FALSE(inspect::refresh_verdict_accepted(
    200, kSince, 121.0, 120.0, {"station_look"}));
  // The pose hint is never a verdict, whatever the timing.
  EXPECT_FALSE(inspect::refresh_verdict_accepted(
    200, kSince, 50.0, 120.0, {"station_placed_hint"}));
}

TEST(InspectStationLedger, ARefreshReleasesOnlyOnANewerStationLookVerdict)
{
  constexpr std::int64_t kSince = 100;
  // The live B7 failure: the pose hint is newer than the request but is not a verdict.
  EXPECT_FALSE(inspect::refresh_verdict_released(
    200, kSince, {"station_placed_hint"}));
  EXPECT_FALSE(inspect::refresh_verdict_released(200, kSince, {}));
  // A station_look answer older than the request does not release either.
  EXPECT_FALSE(inspect::refresh_verdict_released(100, kSince, {"station_look"}));
  // The freshest station_look verdict releases; a hint-tagged one cannot.
  EXPECT_TRUE(inspect::refresh_verdict_released(200, kSince, {"station_look"}));
  EXPECT_TRUE(inspect::refresh_verdict_released(200, kSince, {"station_look", "geometry"}));
  EXPECT_FALSE(inspect::refresh_verdict_released(
    200, kSince, {"station_look", "station_placed_hint"}));
}

TEST(InspectStationLedger, APlaceIsRetriedOnlyWhenNotRetrackedAndTheGateFailed)
{
  // One bounded retry after REPLACED_NOT_RETRACKED whose pad gate failed.
  EXPECT_TRUE(inspect::place_retry_allowed(true, true, false, false, 0U, 1U));
  // A good gate, a held product, a stranded reservation, or an exhausted budget: no retry.
  EXPECT_FALSE(inspect::place_retry_allowed(true, false, false, false, 0U, 1U));
  EXPECT_FALSE(inspect::place_retry_allowed(false, true, false, false, 0U, 1U));
  EXPECT_FALSE(inspect::place_retry_allowed(true, true, true, false, 0U, 1U));
  EXPECT_FALSE(inspect::place_retry_allowed(true, true, false, true, 0U, 1U));
  EXPECT_FALSE(inspect::place_retry_allowed(true, true, false, false, 1U, 1U));
  EXPECT_FALSE(inspect::place_retry_allowed(true, true, false, false, 0U, 0U));
}

TEST(InspectStationLedger, ATurnIsRetriedOnlyWhenUnchangedAndNotHeld)
{
  // One bounded retry after REFUSED/FAILED_UNCHANGED with nothing held.
  EXPECT_TRUE(inspect::turn_retry_allowed(true, false, false, 0U, 1U));
  // Held, stranded reservation, a moved/displaced product, or an exhausted budget: no retry.
  EXPECT_FALSE(inspect::turn_retry_allowed(true, true, false, 0U, 1U));
  EXPECT_FALSE(inspect::turn_retry_allowed(true, false, true, 0U, 1U));
  EXPECT_FALSE(inspect::turn_retry_allowed(false, false, false, 0U, 1U));
  EXPECT_FALSE(inspect::turn_retry_allowed(true, false, false, 1U, 1U));
  EXPECT_FALSE(inspect::turn_retry_allowed(true, false, false, 0U, 0U));
}

TEST(InspectStationLedger, OnlyAStationLookObservationIsAVerdict)
{
  using inspect::ObservationVerdict;
  EXPECT_FALSE(inspect::is_station_verdict({"station_placed_hint"}));
  EXPECT_FALSE(inspect::is_station_verdict({}));
  EXPECT_FALSE(inspect::is_station_verdict({"station_look", "station_placed_hint"}));
  EXPECT_TRUE(inspect::is_station_verdict({"station_look"}));
  EXPECT_TRUE(inspect::is_station_verdict({"station_look", "geometry"}));

  // A pose hint is never a verdict, even if its copied identity fields say identified/unknown.
  EXPECT_EQ(
    inspect::station_observation_verdict(false, true, "SIM-CAN-STD", true, false),
    ObservationVerdict::kPending);
  // A fresh station look with a SKU matches.
  EXPECT_EQ(
    inspect::station_observation_verdict(true, true, "SIM-CAN-STD", true, false),
    ObservationVerdict::kIdentified);
  // A fresh station look that says unknown/needs-human is unresolved; not-yet is pending.
  EXPECT_EQ(
    inspect::station_observation_verdict(true, false, "", false, true),
    ObservationVerdict::kUnresolved);
  EXPECT_EQ(
    inspect::station_observation_verdict(true, false, "", false, false),
    ObservationVerdict::kPending);
}

TEST(InspectStationLedger, ThePadPoseGateRequiresTrackedFreeAndWithinTolerance)
{
  constexpr double kPadX = -1.10;
  constexpr double kPadY = -0.80;
  constexpr double kExpectedZ = 0.811;  // pad top 0.750 + can half height 0.061
  constexpr double kTolerance = 0.08;
  constexpr double kZTolerance = 0.02;
  EXPECT_TRUE(inspect::pad_pose_good(
    true, true, -1.10, -0.80, kExpectedZ, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
  EXPECT_TRUE(inspect::pad_pose_good(
    true, true, -1.06, -0.76, kExpectedZ, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
  EXPECT_FALSE(inspect::pad_pose_good(
    false, true, -1.10, -0.80, kExpectedZ, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
  EXPECT_FALSE(inspect::pad_pose_good(
    true, false, -1.10, -0.80, kExpectedZ, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
  // The live defect: x/y on the pad but the tray z 0.631 instead of the pad z 0.811.
  EXPECT_FALSE(inspect::pad_pose_good(
    true, true, -1.10, -0.80, 0.631, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
  // The same x/y at the pad z is accepted.
  EXPECT_TRUE(inspect::pad_pose_good(
    true, true, -1.10, -0.80, 0.811, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
  // The live tray pose 0.9019 m from the pad is rejected on x/y.
  EXPECT_FALSE(inspect::pad_pose_good(
    true, true, -1.10, 0.1019, 0.631, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
  // Attempt 13: the world state was 1.4389 m from the pad with the correct pad z 0.811; the
  // place must not be accepted as on-pad.
  EXPECT_FALSE(inspect::pad_pose_good(
    true, true, -1.10, 0.6389, 0.811, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
  EXPECT_FALSE(inspect::pad_pose_good(
    true, true, -1.10, -0.71, kExpectedZ, kPadX, kPadY, kExpectedZ, kTolerance, kZTolerance));
}

TEST(InspectStationLedger, TheConfirmStandoffGrowsForTallProducts)
{
  constexpr double kShort = 0.30;
  constexpr double kTall = 0.38;
  constexpr double kTallHeight = 0.21;
  EXPECT_DOUBLE_EQ(
    inspect::pad_confirm_standoff_m(0.122, kShort, kTall, kTallHeight), kShort);
  EXPECT_DOUBLE_EQ(
    inspect::pad_confirm_standoff_m(0.200, kShort, kTall, kTallHeight), kShort);
  EXPECT_DOUBLE_EQ(
    inspect::pad_confirm_standoff_m(0.290, kShort, kTall, kTallHeight), kTall);
  EXPECT_DOUBLE_EQ(
    inspect::pad_confirm_standoff_m(0.210, kShort, kTall, kTallHeight), kShort);
  EXPECT_DOUBLE_EQ(
    inspect::pad_confirm_standoff_m(0.211, kShort, kTall, kTallHeight), kTall);

  // The perception crop guard's 30 px margin at 720 px (the crop is 1.2x the larger extent):
  // the can at 0.30 m, the 0.200 m bottle at 0.30 m, and the large bottle at 0.38 m all fit.
  const double fx = (1280.0 / 2.0) / std::tan(1.48 / 2.0);
  for (const auto & [height, standoff] :
    {std::pair<double, double>{0.122, kShort}, {0.200, kShort}, {0.290, kTall}})
  {
    const double side_px = 1.2 * height / standoff * fx;
    EXPECT_GT((720.0 - side_px) / 2.0, 30.0) << "height " << height << " standoff " << standoff;
  }
}

TEST(InspectStationLedger, ThePadConfirmPoseIsThePilotCanView)
{
  // The pilot's proven reference for a 0.122 m can on the pad: target centre z = pad + height/2.
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kPadZ = 0.75;
  constexpr double kCanHeight = 0.122;
  const double target_z = kPadZ + kCanHeight / 2.0;
  const inspect::PadConfirmPose pose = inspect::direct_pad_confirm_pose(
    -1.10, -0.80, target_z, 0.30, 36.0 * kPi / 180.0);

  EXPECT_NEAR(target_z, 0.811, 1.0e-9);
  EXPECT_NEAR(pose.eye_x, -1.10, 1.0e-9);
  EXPECT_NEAR(pose.eye_y, -0.5573, 1.0e-4);
  EXPECT_NEAR(pose.eye_z, 0.9873, 1.0e-4);
  EXPECT_NEAR(pose.qx, 0.0, 1.0e-12);
  EXPECT_NEAR(pose.qw, 0.0, 1.0e-12);
  EXPECT_NEAR(pose.qy, 0.891007, 1.0e-6);
  EXPECT_NEAR(pose.qz, -0.453990, 1.0e-6);

  // Optical +z (the boresight) points from the eye at the product centre.
  const double z_x = 2.0 * (pose.qx * pose.qz + pose.qy * pose.qw);
  const double z_y = 2.0 * (pose.qy * pose.qz - pose.qx * pose.qw);
  const double z_z = 1.0 - 2.0 * (pose.qx * pose.qx + pose.qy * pose.qy);
  const double to_x = -1.10 - pose.eye_x;
  const double to_y = -0.80 - pose.eye_y;
  const double to_z = target_z - pose.eye_z;
  const double norm = std::sqrt(to_x * to_x + to_y * to_y + to_z * to_z);
  EXPECT_NEAR(norm, 0.30, 1.0e-9);
  EXPECT_NEAR(z_x, to_x / norm, 1.0e-9);
  EXPECT_NEAR(z_y, to_y / norm, 1.0e-9);
  EXPECT_NEAR(z_z, to_z / norm, 1.0e-9);

  // Framing: the can's 1.2x crop side at 0.30 m is inside the 720 px frame with the 30 px margin
  // the perception guard requires (fx from the 1.48 rad horizontal field over 1280 px).
  const double fx = (1280.0 / 2.0) / std::tan(1.48 / 2.0);
  const double side_px = 1.2 * kCanHeight / 0.30 * fx;
  EXPECT_GT((720.0 - side_px) / 2.0, 30.0);
}
