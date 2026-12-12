// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <limits>

#include "restocker_task_executor/turn_replace_geometry.hpp"

#ifndef TURN_REPLACE_GEOMETRY_ONLY
#include "restocker_task_executor/grasp_candidates.hpp"
#include "restocker_world_state/world_state.hpp"
#endif

namespace restocker_task_executor
{
namespace
{

TEST(TurnReplaceGeometry, ATrayEntryNoLookRefreshedIsNotEvidenceOfWhatStandsThere)
{
  EXPECT_TRUE(neighbour_is_fresh(5.0, 90.0));
  EXPECT_TRUE(neighbour_is_fresh(90.0, 90.0));
  EXPECT_FALSE(neighbour_is_fresh(90.1, 90.0));
  EXPECT_FALSE(neighbour_is_fresh(std::nan(""), 90.0));
  EXPECT_TRUE(neighbour_is_fresh(1000.0, 0.0)) << "a non-positive bound keeps every entry";
}

constexpr double kPi = 3.14159265358979323846;

// The executor's side grasp: +x up, +z the horizontal approach, +y closing; the grasp centre sits
// 0.14 m along tool0 +z.
Eigen::Isometry3d tool0_from_center()
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation().z() = 0.14;
  return t;
}

Eigen::Isometry3d grasp_tool0_straight_out(const Eigen::Vector3d & center)
{
  const Eigen::Vector3d approach(0.0, -1.0, 0.0);  // from the robot toward the tray
  Eigen::Isometry3d g = Eigen::Isometry3d::Identity();
  g.translation() = center;
  g.linear().col(0) = Eigen::Vector3d::UnitZ();
  g.linear().col(1) = approach.cross(Eigen::Vector3d::UnitZ());
  g.linear().col(2) = approach;
  return g * tool0_from_center().inverse();
}

TEST(TurnReplaceGeometry, RequestBoundsRefuseTooLargeTurnsAndOutOfRangeForwardDistance)
{
  const TurnReplaceGeometryConfig config;
  EXPECT_FALSE(validate_turn_request(45.0, 0.08, config).has_value());
  EXPECT_FALSE(validate_turn_request(-45.0, 0.08, config).has_value());
  EXPECT_FALSE(validate_turn_request(0.0, 0.08, config).has_value());
  EXPECT_TRUE(validate_turn_request(45.5, 0.08, config).has_value());
  EXPECT_TRUE(validate_turn_request(-90.0, 0.08, config).has_value());
  EXPECT_TRUE(validate_turn_request(std::numeric_limits<double>::quiet_NaN(), 0.08, config).has_value());
  EXPECT_TRUE(validate_turn_request(10.0, 0.0, config).has_value());
  EXPECT_TRUE(validate_turn_request(10.0, 0.2, config).has_value());
}

TEST(TurnReplaceGeometry, TheLegsLiftCarryTowardTheRobotTurnAboutTheProductAxisAndSetDown)
{
  const Eigen::Vector3d center(-0.2115, -0.68, 0.681);
  const auto grasp = grasp_tool0_straight_out(center);
  const TurnReplaceGeometryConfig config;
  const double turn = -45.0 * kPi / 180.0;
  const auto poses = build_turn_replace_poses(grasp, tool0_from_center(), turn, config);
  ASSERT_TRUE(poses.has_value());

  const auto center_of = [&](const Eigen::Isometry3d & tool0) {
      return Eigen::Vector3d((tool0 * tool0_from_center()).translation());
    };
  EXPECT_NEAR((center_of(poses->lift) - center).z(), config.lift_m, 1e-9);
  EXPECT_NEAR((center_of(poses->lift) - center).head<2>().norm(), 0.0, 1e-9);
  // Toward the robot is +y here (the grasp approaches along -y).
  EXPECT_NEAR((center_of(poses->forward) - center).y(), config.forward_m, 1e-9);
  EXPECT_NEAR((center_of(poses->forward) - center).x(), 0.0, 1e-9);
  // The turn keeps the grasp centre where it is and rotates the frame about vertical.
  EXPECT_NEAR((center_of(poses->turned) - center_of(poses->forward)).norm(), 0.0, 1e-9);
  const Eigen::Matrix3d delta = poses->turned.linear() * poses->forward.linear().transpose();
  const Eigen::AngleAxisd angle(delta);
  EXPECT_NEAR(std::abs(angle.angle()), 45.0 * kPi / 180.0, 1e-9);
  EXPECT_NEAR(std::abs(angle.axis().z()), 1.0, 1e-9);
  // The product axis (tool0 +x) stays vertical through the turn.
  EXPECT_NEAR(poses->turned.linear().col(0).z(), 1.0, 1e-12);
  // Descent ends set_down_clearance above the original height, at the target spot.
  EXPECT_NEAR(center_of(poses->descended).z() - center.z(), config.set_down_clearance_m, 1e-9);
  EXPECT_NEAR(
    (poses->target_xy - (center.head<2>() + Eigen::Vector2d(0.0, config.forward_m))).norm(), 0.0, 1e-9);
  // The retreat backs out along the turned approach.
  const Eigen::Vector3d back = poses->retreat.translation() - poses->descended.translation();
  EXPECT_NEAR(back.norm(), config.retreat_m, 1e-9);
  EXPECT_NEAR(back.dot(poses->turned.linear().col(2)), -config.retreat_m, 1e-9);
  // The ladder goes back over the original spot at the original orientation.
  EXPECT_NEAR((center_of(poses->return_over) - center).head<2>().norm(), 0.0, 1e-9);
  EXPECT_NEAR((poses->return_over.linear() - grasp.linear()).norm(), 0.0, 1e-12);
  EXPECT_NEAR(center_of(poses->return_descended).z() - center.z(), config.set_down_clearance_m, 1e-9);
}

TEST(TurnReplaceGeometry, ANonHorizontalGraspIsNotATurnCandidate)
{
  Eigen::Isometry3d tilted = grasp_tool0_straight_out(Eigen::Vector3d(0, -0.7, 0.7));
  tilted.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()) * tilted.linear();
  EXPECT_FALSE(build_turn_replace_poses(tilted, tool0_from_center(), 0.1, {}).has_value());
}

TEST(TurnReplaceGeometry, TheOccupancyCheckRefusesAnOccupiedSpot)
{
  const TurnReplaceGeometryConfig config;
  const Eigen::AlignedBox2d tray(Eigen::Vector2d(-0.68, -1.055), Eigen::Vector2d(0.68, -0.545));
  const std::vector<TrayFootprint> others{{"sim:neighbour", Eigen::Vector2d(-0.2115, -0.62), 0.033}};
  // 0.06 m centre distance, 0.066 m of footprints: overlapping.
  const auto check = check_target_spot(Eigen::Vector2d(-0.2115, -0.68), 0.033, others, tray, config);
  EXPECT_EQ(check.verdict, SpotVerdict::kOccupied);
  EXPECT_NE(check.detail.find("sim:neighbour"), std::string::npos);
}

TEST(TurnReplaceGeometry, TheOccupancyCheckRefusesALessThanTwoCentimetreEdgeMargin)
{
  const TurnReplaceGeometryConfig config;
  const Eigen::AlignedBox2d tray(Eigen::Vector2d(-0.68, -1.055), Eigen::Vector2d(0.68, -0.545));
  // 0.02 m margin needs the centre at least 0.053 m inside the front edge: -0.60 passes, -0.57 not.
  EXPECT_EQ(check_target_spot(Eigen::Vector2d(0.0, -0.60), 0.033, {}, tray, config).verdict, SpotVerdict::kFree);
  const auto edge = check_target_spot(Eigen::Vector2d(0.0, -0.57), 0.033, {}, tray, config);
  EXPECT_EQ(edge.verdict, SpotVerdict::kEdgeMargin);
  EXPECT_LT(edge.margin_m, 0.02);
  // A larger product (0.045 m large bottle) at the same centre no longer fits.
  EXPECT_EQ(check_target_spot(Eigen::Vector2d(0.0, -0.60), 0.045, {}, tray, config).verdict, SpotVerdict::kEdgeMargin);
}

TEST(TurnReplaceGeometry, ASpotBesideNeighboursAtTheShowcasePitchIsFree)
{
  const TurnReplaceGeometryConfig config;
  const Eigen::AlignedBox2d tray(Eigen::Vector2d(-0.68, -1.055), Eigen::Vector2d(0.68, -0.545));
  // The Tier 1 spot: the can at (-0.2115, -0.60) with its former row mates 0.13 m to the side and
  // the next row 0.158 m behind.
  const std::vector<TrayFootprint> others{
    {"a", Eigen::Vector2d(-0.341, -0.68), 0.033}, {"b", Eigen::Vector2d(-0.2115, -0.758), 0.033},
    {"c", Eigen::Vector2d(-0.07, -0.68), 0.045}};
  const auto check = check_target_spot(Eigen::Vector2d(-0.2115, -0.60), 0.033, others, tray, config);
  EXPECT_EQ(check.verdict, SpotVerdict::kFree) << check.detail;
}

// CMB-117B: a refused straight set-down may have a feasible direction.
const Eigen::AlignedBox2d & showcase_tray()
{
  static const Eigen::AlignedBox2d tray(
    Eigen::Vector2d(-0.68, -1.055), Eigen::Vector2d(0.68, -0.545));
  return tray;
}

TEST(TurnReplaceGeometry, ACarryHeadingRotatesTheCarryDirectionAboutTheVertical)
{
  const Eigen::Vector3d center(0.0, -0.68, 0.681);
  const auto grasp = grasp_tool0_straight_out(center);
  TurnReplaceGeometryConfig config;
  config.carry_heading_deg = 90.0;
  const auto poses = build_turn_replace_poses(grasp, tool0_from_center(), 0.0, config);
  ASSERT_TRUE(poses.has_value());
  // Straight out is +y (toward the robot is +y in this fixture); 90 degrees makes it sideways.
  const Eigen::Vector2d moved = poses->target_xy - poses->original_xy;
  EXPECT_NEAR(moved.norm(), config.forward_m, 1e-9);
  EXPECT_NEAR(std::abs(moved.x()), config.forward_m, 1e-9);
  EXPECT_NEAR(moved.y(), 0.0, 1e-9);
}

TEST(TurnReplaceGeometry, AFreeStraightSpotIsKeptEvenWhenOthersWouldAlsoFit)
{
  const TurnReplaceGeometryConfig config;
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(0.0, -0.68, 0.681));
  const auto search = choose_set_down(
    grasp, tool0_from_center(), 0.3, 0.08, 0.033, {}, showcase_tray(), config);
  ASSERT_TRUE(search.choice.has_value());
  EXPECT_NEAR(search.choice->forward_m, 0.08, 1e-12);
  EXPECT_NEAR(search.choice->heading_deg, 0.0, 1e-12);
}

TEST(TurnReplaceGeometry, ATrayEdgeRefusalFallsBackToAnAngledOrShorterSpotOrRefuses)
{
  const TurnReplaceGeometryConfig config;
  // A front-row product at the tray's edge: forward would leave the tray (the pilot's -58 mm).
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(0.0, -0.60, 0.681));
  const auto search = choose_set_down(
    grasp, tool0_from_center(), 0.3, 0.08, 0.033, {}, showcase_tray(), config);
  if (search.choice) {
    EXPECT_EQ(search.choice->spot.verdict, SpotVerdict::kFree);
  } else {
    EXPECT_NE(search.refusal_detail.find("edge"), std::string::npos) << search.refusal_detail;
  }
}

TEST(TurnReplaceGeometry, ANeighbourAheadEitherGetsAFreeSpotThatPassesEveryCheckOrARefusal)
{
  const TurnReplaceGeometryConfig config;
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(0.0, -0.80, 0.681));
  // A neighbour right where the straight 8 cm lands.
  const std::vector<TrayFootprint> others{{"sim:ahead", Eigen::Vector2d(0.0, -0.72), 0.033}};
  const auto search = choose_set_down(
    grasp, tool0_from_center(), 0.3, 0.08, 0.033, others, showcase_tray(), config);
  if (search.choice) {
    EXPECT_EQ(
      check_set_down(search.choice->poses, 0.033, others, showcase_tray(), config).verdict,
      SpotVerdict::kFree);
  } else {
    EXPECT_FALSE(search.refusal_detail.empty());
  }
}

TEST(TurnReplaceGeometry, WhenNothingIsFreeTheRefusalNamesTheStraightSpot)
{
  const TurnReplaceGeometryConfig config;
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(0.0, -0.80, 0.681));
  // Boxed in on every side by products and a too-narrow tray.
  const Eigen::AlignedBox2d narrow(Eigen::Vector2d(-0.06, -0.86), Eigen::Vector2d(0.06, -0.74));
  const auto search = choose_set_down(
    grasp, tool0_from_center(), 0.3, 0.08, 0.033, {}, narrow, config);
  EXPECT_FALSE(search.choice.has_value());
  EXPECT_FALSE(search.refusal_detail.empty());
}

// CMB-117B: the open fingers (0.14 m long, 0.053..0.071 m either side of the axis at the release)
// sweep sideways once the gripper is turned; a row mate 0.132 m to the side that clears the straight
// jaws is struck by the turned ones (pilot 6: objects 18 and 5 against the fingers at -41 deg).
TEST(TurnReplaceGeometry, TurnedFingersStrikeRowMatesThatTheStraightFingersClear)
{
  const TurnReplaceGeometryConfig config;
  const Eigen::Vector2d center(-0.206, -0.677);
  const std::vector<TrayFootprint> mates{
    {"left", center + Eigen::Vector2d(-0.132, 0.0), 0.045},
    {"right", center + Eigen::Vector2d(0.132, 0.0), 0.045}};
  const Eigen::Vector2d straight(0.0, -1.0);  // from the robot toward the tray
  EXPECT_EQ(
    check_finger_clearance(center, straight, 0.033, mates, config).verdict, SpotVerdict::kFree);
  const double turn = -41.0 * kPi / 180.0;
  const Eigen::Vector2d turned(
    std::cos(turn) * straight.x() - std::sin(turn) * straight.y(),
    std::sin(turn) * straight.x() + std::cos(turn) * straight.y());
  const auto check = check_finger_clearance(center, turned, 0.033, mates, config);
  EXPECT_EQ(check.verdict, SpotVerdict::kOccupied);
  EXPECT_NE(check.detail.find("finger"), std::string::npos);
}

TEST(TurnReplaceGeometry, TheFingerBoxIsCentredOnTheGraspCentreSoItReachesAheadAsWellAsBehind)
{
  const TurnReplaceGeometryConfig config;
  const Eigen::Vector2d center(0.0, -0.8);
  const Eigen::Vector2d toward_tray(0.0, -1.0);
  // Level with the centre and 0.06 m off axis: between the fingers' lateral extent: struck.
  const std::vector<TrayFootprint> beside{{"beside", center + Eigen::Vector2d(0.09, 0.0), 0.033}};
  EXPECT_EQ(
    check_finger_clearance(center, toward_tray, 0.033, beside, config).verdict,
    SpotVerdict::kOccupied);
  // 0.05 m ahead of the centre, off axis beyond the outer face: still beside the finger tip.
  const std::vector<TrayFootprint> ahead{{"ahead", center + Eigen::Vector2d(0.09, -0.05), 0.033}};
  EXPECT_EQ(
    check_finger_clearance(center, toward_tray, 0.033, ahead, config).verdict,
    SpotVerdict::kOccupied);
  // 0.15 m ahead or behind on axis: past the finger ends.
  for (const double dy : {-0.15, 0.15}) {
    const std::vector<TrayFootprint> far{{"far", center + Eigen::Vector2d(0.0, dy), 0.033}};
    EXPECT_EQ(
      check_finger_clearance(center, toward_tray, 0.033, far, config).verdict, SpotVerdict::kFree)
      << dy;
  }
}

TEST(TurnReplaceGeometry, TheSetDownSearchPicksASpotWhoseTurnedFingersAreClear)
{
  const TurnReplaceGeometryConfig config;
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(-0.2058, -0.758, 0.681));
  // Row mates at +-0.132 of the straight 8 cm spot and a bottle behind it, as in pilot 6.
  const std::vector<TrayFootprint> others{
    {"left", Eigen::Vector2d(-0.338, -0.677), 0.045},
    {"right", Eigen::Vector2d(-0.074, -0.677), 0.033}};
  const auto search = choose_set_down(
    grasp, tool0_from_center(), -41.0 * kPi / 180.0, 0.08, 0.033, others, showcase_tray(), config);
  if (search.choice) {
    EXPECT_EQ(check_set_down(search.choice->poses, 0.033, others, showcase_tray(), config).verdict,
      SpotVerdict::kFree);
    EXPECT_LE(std::abs(search.choice->heading_deg), 35.0 + 1e-9) << "sideways 90 deg is dropped";
  } else {
    EXPECT_NE(search.refusal_detail.find("finger"), std::string::npos) << search.refusal_detail;
  }
}

TEST(TurnReplaceGeometry, TheSetDownSearchNeverTriesAHeadingBeyondThirtyFiveDegrees)
{
  const TurnReplaceGeometryConfig config;
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(0.0, -0.60, 0.681));
  const auto search = choose_set_down(
    grasp, tool0_from_center(), 0.3, 0.08, 0.033, {}, showcase_tray(), config);
  if (search.choice) {
    EXPECT_LE(std::abs(search.choice->heading_deg), 35.0 + 1e-9);
  }
}

// ---- CMB-126: the inspection station and the discard box ----------------------------------------

constexpr double kPadHalf = 0.15;
constexpr double kCavityHalf = 0.16;

TurnReplaceGeometryConfig station_config(
  const Eigen::Vector2d & pad_centre, double set_down_base_z)
{
  TurnReplaceGeometryConfig config;
  config.surface = TurnReplaceSurface::kInspectionStation;
  config.forward_m = 0.0;
  config.set_down_target_xy = pad_centre;
  config.set_down_base_z_m = set_down_base_z;
  return config;
}

TEST(TurnReplaceGeometry, ATargetOutsideTheStockTrayIsStillAnEdgeRefusal)
{
  // The shipped tray rule does not move: 0.2 m outside the stock AABB is an edge refusal with a
  // negative margin, not a surface placement.
  const auto check = check_target_spot(Eigen::Vector2d(0.0, -0.35), 0.033, {}, showcase_tray(), {});
  EXPECT_EQ(check.verdict, SpotVerdict::kEdgeMargin);
  EXPECT_LT(check.margin_m, 0.0);
}

TEST(TurnReplaceGeometry, AStationPlaceAtZeroForwardKeepsTheAxisBitIdenticalAcrossTheFifteenDegreeLegs)
{
  const Eigen::Vector2d pad(0.0, -0.80);
  const double base_z = 0.861;  // pad top + half height + the grasp's axial offset
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(pad.x(), pad.y(), base_z));
  const auto config = station_config(pad, base_z);
  const double turn = 45.0 * kPi / 180.0;
  const auto legs = 3;  // 45 degrees in 15-degree legs
  const auto first = build_turn_replace_poses(grasp, tool0_from_center(), turn / legs, config);
  ASSERT_TRUE(first.has_value());
  const Eigen::Vector2d first_xy =
    (first->turned * tool0_from_center()).translation().head<2>();
  EXPECT_LT((first_xy - pad).norm(), 1e-12);
  double last_yaw = 0.0;
  for (int leg = 1; leg <= legs; ++leg) {
    const auto poses = build_turn_replace_poses(
      grasp, tool0_from_center(), turn * leg / legs, config);
    ASSERT_TRUE(poses.has_value());
    const Eigen::Vector2d xy = (poses->turned * tool0_from_center()).translation().head<2>();
    EXPECT_LT((xy - first_xy).norm(), 1e-12) << "leg " << leg;
    const Eigen::Matrix3d delta = poses->turned.linear() * first->turned.linear().transpose();
    const double yaw = Eigen::AngleAxisd(delta).angle();
    EXPECT_GE(yaw, last_yaw - 1e-12) << "leg " << leg;
    last_yaw = yaw;
  }
  // The descent is referenced to the pad, not to the tray the grasp came from.
  const auto full = build_turn_replace_poses(grasp, tool0_from_center(), turn, config);
  ASSERT_TRUE(full.has_value());
  EXPECT_NEAR(
    (full->descended * tool0_from_center()).translation().z(),
    base_z + config.set_down_clearance_m, 1e-12);
  EXPECT_LT((full->target_xy - pad).norm(), 1e-12);
}

TEST(TurnReplaceGeometry, AStationSpotKeepsTenMillimetresFromThePadEdgeAndThePadMustBeEmpty)
{
  const Eigen::AlignedBox2d pad(
    Eigen::Vector2d(-kPadHalf, -0.80 - kPadHalf), Eigen::Vector2d(kPadHalf, -0.80 + kPadHalf));
  TurnReplaceGeometryConfig config;
  config.surface = TurnReplaceSurface::kInspectionStation;
  const Eigen::Vector2d centre(0.0, -0.80);
  // The footprint (r + 10 mm) fits; r + 5 mm does not.
  EXPECT_EQ(
    check_station_spot(
      Eigen::Vector2d(kPadHalf - 0.033 - 0.01 - 1e-6, -0.80), 0.033, {}, pad, config).verdict,
    SpotVerdict::kFree);
  const auto edge = check_station_spot(
    Eigen::Vector2d(kPadHalf - 0.033 - 0.005, -0.80), 0.033, {}, pad, config);
  EXPECT_EQ(edge.verdict, SpotVerdict::kEdgeMargin);
  EXPECT_LT(edge.margin_m, 0.01);
  // An empty pad is free; any other product on it is not.
  EXPECT_EQ(check_station_spot(centre, 0.033, {}, pad, config).verdict, SpotVerdict::kFree);
  const std::vector<TrayFootprint> on_pad{{"sim:on_pad", centre + Eigen::Vector2d(0.05, 0.0), 0.033}};
  const auto occupied = check_station_spot(centre, 0.033, on_pad, pad, config);
  EXPECT_EQ(occupied.verdict, SpotVerdict::kOccupied);
  EXPECT_NE(occupied.detail.find("sim:on_pad"), std::string::npos);
  // A product just outside the pad but touching its edge still means "not empty".
  const std::vector<TrayFootprint> touching{
    {"sim:touching", Eigen::Vector2d(kPadHalf + 0.02, -0.80), 0.033}};
  EXPECT_EQ(
    check_station_spot(centre, 0.033, touching, pad, config).verdict, SpotVerdict::kOccupied);
}

TEST(TurnReplaceGeometry, ALaneMemberWithAStalePadPoseIsNotAPadOccupant)
{
  // CMB-126 B8: the placement into lane_01 commits before the next lane look refreshes the pose;
  // the world state still carries the old pad pose. The lane membership makes it not an occupant.
  const Eigen::AlignedBox2d pad(
    Eigen::Vector2d(-kPadHalf, -0.80 - kPadHalf), Eigen::Vector2d(kPadHalf, -0.80 + kPadHalf));
  TurnReplaceGeometryConfig config;
  config.surface = TurnReplaceSurface::kInspectionStation;
  const Eigen::Vector2d centre(0.0, -0.80);
  const std::vector<TrayFootprint> stale_pad{
    {"sim:stock_gen_004_01", centre, 0.033}};
  // Without the lane filter the stale pose is an occupant, exactly the B8 refusal.
  EXPECT_EQ(
    check_station_spot(centre, 0.033, stale_pad, pad, config).verdict, SpotVerdict::kOccupied);
  const auto filtered = without_lane_members(stale_pad, {"sim:stock_gen_004_01"});
  EXPECT_TRUE(filtered.empty());
  EXPECT_EQ(
    check_station_spot(centre, 0.033, filtered, pad, config).verdict, SpotVerdict::kFree);
  // A product at the pad with no lane membership is still an occupant.
  const std::vector<TrayFootprint> on_pad{{"sim:stock_gen_006_01", centre, 0.033}};
  EXPECT_EQ(
    check_station_spot(centre, 0.033, on_pad, pad, config).verdict, SpotVerdict::kOccupied);
  EXPECT_EQ(without_lane_members(on_pad, {"sim:stock_gen_004_01"}).size(), 1U);
}

TEST(TurnReplaceGeometry, ADiscardDropKeepsTheWallClearanceStopsAboveTheRimAndRetreatsVertically)
{
  const Eigen::AlignedBox2d cavity(
    Eigen::Vector2d(-kCavityHalf, -0.80 - kCavityHalf),
    Eigen::Vector2d(kCavityHalf, -0.80 + kCavityHalf));
  TurnReplaceGeometryConfig config;
  config.surface = TurnReplaceSurface::kDiscard;
  config.forward_m = 0.0;
  const Eigen::Vector2d centre(0.0, -0.80);
  // The wall keeps r + 10 mm; r + 5 mm and a footprint crossing the wall are refused.
  EXPECT_EQ(
    check_discard_spot(
      Eigen::Vector2d(kCavityHalf - 0.033 - 0.01 - 1e-6, -0.80), 0.033, cavity, config).verdict,
    SpotVerdict::kFree);
  EXPECT_EQ(
    check_discard_spot(
      Eigen::Vector2d(kCavityHalf - 0.033 - 0.005, -0.80), 0.033, cavity, config).verdict,
    SpotVerdict::kEdgeMargin);
  EXPECT_EQ(
    check_discard_spot(
      Eigen::Vector2d(kCavityHalf - 0.02, -0.80), 0.045, cavity, config).verdict,
    SpotVerdict::kEdgeMargin);

  const double rim_z = 0.18;
  const double base_z = rim_z + 0.061;  // the fixture's half height + axial offset
  config.set_down_target_xy = centre;
  config.set_down_base_z_m = base_z;
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(centre.x(), centre.y(), base_z));
  const auto poses = build_turn_replace_poses(grasp, tool0_from_center(), 0.0, config);
  ASSERT_TRUE(poses.has_value());
  // The release is a drop: the base ends discard_drop_clearance above the rim.
  EXPECT_NEAR(
    (poses->descended * tool0_from_center()).translation().z(),
    base_z + config.discard_drop_clearance_m, 1e-12);
  // The retreat is pure +Z; the turned-approach retreat would drag the open jaws through a wall.
  const Eigen::Vector3d back = poses->retreat.translation() - poses->descended.translation();
  EXPECT_NEAR(back.x(), 0.0, 1e-12);
  EXPECT_NEAR(back.y(), 0.0, 1e-12);
  EXPECT_NEAR(back.z(), config.retreat_m, 1e-12);
  EXPECT_LT((poses->target_xy - centre).norm(), 1e-12);
}

TEST(TurnReplaceGeometry, ADiscardCarryRetractsAlongTheApproachBeforeItSlidesToTheBox)
{
  const Eigen::Vector2d pad(-1.10, -0.80);
  const Eigen::Vector2d box(-1.48, -0.80);
  const double grasp_base_z = 0.861;
  const double box_base_z = 0.241;
  auto config = station_config(pad, grasp_base_z);
  config.surface = TurnReplaceSurface::kDiscard;
  config.set_down_target_xy = box;
  config.set_down_base_z_m = box_base_z;
  const auto grasp = grasp_tool0_straight_out(
    Eigen::Vector3d(pad.x(), pad.y(), grasp_base_z));
  const auto poses = build_turn_replace_poses(grasp, tool0_from_center(), 0.0, config);
  ASSERT_TRUE(poses.has_value());
  const auto centre_of = [&](const Eigen::Isometry3d & tool0) {
      return (tool0 * tool0_from_center()).translation();
    };
  const Eigen::Vector3d lift = centre_of(poses->lift);
  const Eigen::Vector3d retract = centre_of(poses->carry_retract);
  const Eigen::Vector3d slide = centre_of(poses->carry_slide);
  const Eigen::Vector3d forward = centre_of(poses->forward);
  // The retract first moves toward the robot (+y) along the approach, at the lift height.
  EXPECT_NEAR(retract.x(), lift.x(), 1e-12);
  EXPECT_NEAR(retract.y() - lift.y(), config.discard_carry_retract_m, 1e-12);
  EXPECT_NEAR(retract.z(), lift.z(), 1e-12);
  // It must clear the fingers past the product surface, not just move a little.
  EXPECT_GT(config.discard_carry_retract_m, config.finger_half_length_m + 0.033);
  // The slide keeps the retracted y and takes the box x; the advance returns to the box y.
  EXPECT_NEAR(slide.x(), box.x(), 1e-12);
  EXPECT_NEAR(slide.y(), retract.y(), 1e-12);
  EXPECT_NEAR(forward.x(), box.x(), 1e-12);
  EXPECT_NEAR(forward.y(), box.y(), 1e-12);
  EXPECT_NEAR(forward.z(), lift.z(), 1e-12);
  // The descent is still the box drop above the rim.
  EXPECT_NEAR(
    centre_of(poses->descended).z(), box_base_z + config.discard_drop_clearance_m, 1e-12);
}

TEST(TurnReplaceGeometry, AStationPlaceRaisesTheCarryAboveTheTallestTrayProduct)
{
  // 002_04 is carried from its tray pose to the pad across the tray row, where the 0.29 m bottle
  // stands. The pad-referenced lift (0.891) left the held can's base at 0.78, below that bottle's
  // 0.86 top; the minimum carry z raises the whole carry first.
  const Eigen::Vector2d pad(-1.10, -0.80);
  auto config = station_config(pad, 0.861);
  config.carry_via_retract = true;
  config.minimum_carry_z_m = 0.991;
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(0.33518, -0.91378, 0.681));
  const auto poses = build_turn_replace_poses(grasp, tool0_from_center(), 0.0, config);
  ASSERT_TRUE(poses.has_value());
  const auto centre_of = [&](const Eigen::Isometry3d & tool0) {
      return (tool0 * tool0_from_center()).translation();
    };
  EXPECT_NEAR(centre_of(poses->lift).z(), 0.991, 1e-12);
  EXPECT_NEAR(centre_of(poses->carry_retract).z(), 0.991, 1e-12);
  EXPECT_NEAR(centre_of(poses->carry_slide).z(), 0.991, 1e-12);
  EXPECT_NEAR(centre_of(poses->forward).z(), 0.991, 1e-12);
  // The pad target and support are unchanged; only the carry height rose.
  EXPECT_LT((poses->target_xy - pad).norm(), 1e-12);
  EXPECT_NEAR(
    centre_of(poses->descended).z(), 0.861 + config.set_down_clearance_m, 1e-12);
}

TEST(TurnReplaceGeometry, AStationTurnInPlaceTargetsWhereTheProductStands)
{
  // 006_01 on the pad at (-1.097735, -0.798444): the turn targets that xy, so the forward is the
  // lift pose and no lateral correction sweeps the closed fingers through the product.
  const Eigen::Vector2d product(-1.097735, -0.798444);
  auto config = station_config(product, 0.85 + 0.02);
  config.carry_via_retract = false;
  const auto grasp = grasp_tool0_straight_out(Eigen::Vector3d(product.x(), product.y(), 0.87));
  const auto poses = build_turn_replace_poses(grasp, tool0_from_center(), 0.0, config);
  ASSERT_TRUE(poses.has_value());
  EXPECT_LT((poses->target_xy - product).norm(), 1e-12);
  EXPECT_LT(
    (poses->forward.matrix() - poses->lift.matrix()).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(TurnReplaceGeometry, ARemeasuredStationProductRefreshesTheApproachToItsCurrentPose)
{
  // The campaign's first station turn: the pre-grasp proof ran at the first station pose
  // (-1.1000, -0.7993) and the second observe moved the product to (-1.1083, -0.8202) before the
  // approach; the old line hit the product at 61.1%. The refresh moves the grasp (and every leg)
  // by that displacement while the fixed pad target does not move.
  const Eigen::Vector2d pad(-1.10, -0.80);
  const Eigen::Vector2d product_at_grasp(-1.1000000, -0.7992692);
  const Eigen::Vector2d product_now(-1.1083077, -0.8202462);
  const double grasp_base_z = 0.861;
  const auto config = station_config(pad, grasp_base_z);
  const auto grasp = grasp_tool0_straight_out(
    Eigen::Vector3d(product_at_grasp.x(), product_at_grasp.y(), grasp_base_z));
  const Eigen::Vector3d delta(
    product_now.x() - product_at_grasp.x(), product_now.y() - product_at_grasp.y(), 0.0);
  const auto refreshed = refresh_turn_replace_poses(
    grasp, tool0_from_center(), delta, 0.0, config);
  ASSERT_TRUE(refreshed.has_value());
  const Eigen::Vector3d centre = (refreshed->grasp * tool0_from_center()).translation();
  EXPECT_NEAR(centre.x(), product_now.x(), 1e-9);
  EXPECT_NEAR(centre.y(), product_now.y(), 1e-9);
  EXPECT_NEAR(centre.z(), grasp_base_z, 1e-9);
  // The station target and its support are fixed: only the product-relative grasp moved.
  EXPECT_LT((refreshed->target_xy - pad).norm(), 1e-12);
  EXPECT_NEAR(
    (refreshed->descended * tool0_from_center()).translation().z(),
    grasp_base_z + config.set_down_clearance_m, 1e-12);
  // A non-finite displacement is refused, not applied.
  EXPECT_FALSE(
    refresh_turn_replace_poses(
      grasp, tool0_from_center(),
      Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0), 0.0, config)
    .has_value());
}

TEST(TurnReplaceGeometry, TheSurfaceDecidesTheTurnAndForwardBounds)
{
  TurnReplaceGeometryConfig tray;
  // 46 degrees is refused everywhere; the tray keeps its 2 cm forward minimum.
  EXPECT_TRUE(validate_turn_request(46.0, 0.08, tray).has_value());
  EXPECT_TRUE(validate_turn_request(10.0, 0.0, tray).has_value());
  EXPECT_FALSE(validate_turn_request(10.0, 0.08, tray).has_value());

  auto station = tray;
  station.surface = TurnReplaceSurface::kInspectionStation;
  EXPECT_TRUE(validate_turn_request(46.0, 0.0, station).has_value());
  EXPECT_FALSE(validate_turn_request(10.0, 0.0, station).has_value());

  auto discard = tray;
  discard.surface = TurnReplaceSurface::kDiscard;
  EXPECT_TRUE(validate_turn_request(46.0, 0.0, discard).has_value());
  EXPECT_FALSE(validate_turn_request(0.0, 0.0, discard).has_value());
  EXPECT_TRUE(validate_turn_request(10.0, 0.0, discard).has_value()) << "the box is not turned";

  // The explicit surface overload overrides the configuration's.
  EXPECT_FALSE(
    validate_turn_request(10.0, 0.0, tray, TurnReplaceSurface::kInspectionStation).has_value());
  EXPECT_TRUE(
    validate_turn_request(10.0, 0.0, station, TurnReplaceSurface::kTray).has_value());
}

TEST(TurnReplaceGeometry, FeedLanesAndProductGapsApplyToTheTrayOnly)
{
  const Eigen::AlignedBox2d pad(
    Eigen::Vector2d(-kPadHalf, -0.80 - kPadHalf), Eigen::Vector2d(kPadHalf, -0.80 + kPadHalf));
  // A product 0.25 m ahead of the spot blocks a tray feed lane.
  const std::vector<TrayFootprint> ahead{{"sim:ahead", Eigen::Vector2d(0.04, -1.05), 0.033}};
  const StagingConfig staging;
  EXPECT_EQ(
    check_feed_lanes(
      Eigen::Vector2d(0.0, -0.80), 0.033, Eigen::Vector2d(0.0, 1.0), ahead, staging).verdict,
    SpotVerdict::kOccupied);
  // It is not on the pad, so the station check applies neither the feed lane nor the product gap.
  TurnReplaceGeometryConfig station;
  station.surface = TurnReplaceSurface::kInspectionStation;
  EXPECT_EQ(
    check_station_spot(Eigen::Vector2d(0.0, -0.80), 0.033, ahead, pad, station).verdict,
    SpotVerdict::kFree);
}

#ifndef TURN_REPLACE_GEOMETRY_ONLY
TEST(TurnReplaceGeometry, ABoxOrUnknownProductIsNeverGraspedSoNeverTurned)
{
  using restocker_world_state::ObjectId;
  using restocker_world_state::ProductClass;
  using restocker_world_state::TrackedObject;
  for (const auto product_class : {ProductClass::Box, ProductClass::Unknown}) {
    TrackedObject object;
    object.id = ObjectId{4};
    object.product_class = product_class;
    object.pose_in_world = Eigen::Isometry3d::Identity();
    object.pose_in_world.translation() = Eigen::Vector3d(0.3, -0.8, 0.631);
    object.orientation = restocker_world_state::ObjectOrientation::Upright;
    object.observation_time = rclcpp::Time(9'900'000'000LL, RCL_ROS_TIME);
    SelectedTaskPair selection{ObjectId{4}, restocker_world_state::LaneId{"lane_01"}, 20, 12, 13, {0.033, 0.122}};
    GraspGenerationConfig config{
      {0.0}, 0.071, 0.080, 0.10, 0.12, 0.005, 0.001, 0.035, 0.0, 1.0, 1.0, 1.0, 0.05};
    const auto grasps = generate_upright_cylinder_grasps(
      object, selection, ParallelJawGeometry{0.042, 0.0, 0.035}, tool0_from_center(), config);
    EXPECT_FALSE(grasps.has_value()) << "class " << static_cast<int>(product_class);
  }
}

#endif

}  // namespace
}  // namespace restocker_task_executor
