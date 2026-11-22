// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

// CMB-117B: the staging spot of a turn: where a front product can be carried, turned by up to 90
// degrees and set down, on the tray stock of the eight dev scenes.

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include "restocker_task_executor/turn_replace_geometry.hpp"
#include "staging_dev_layouts.hpp"

namespace restocker_task_executor
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kGraspZ = 0.685;

Eigen::Isometry3d tool0_from_center()
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation().z() = 0.14;
  return t;
}

// The shipped side grasp of a front product: approach from the robot toward the tray (-y).
Eigen::Isometry3d grasp_tool0(double x, double y)
{
  const Eigen::Vector3d approach(0.0, -1.0, 0.0);
  Eigen::Isometry3d g = Eigen::Isometry3d::Identity();
  g.translation() = Eigen::Vector3d(x, y, kGraspZ);
  g.linear().col(0) = Eigen::Vector3d::UnitZ();
  g.linear().col(1) = approach.cross(Eigen::Vector3d::UnitZ());
  g.linear().col(2) = approach;
  return g * tool0_from_center().inverse();
}

Eigen::Vector3d centre_of(const Eigen::Isometry3d & tool0)
{
  return (tool0 * tool0_from_center()).translation();
}

Eigen::AlignedBox2d tray()
{
  return Eigen::AlignedBox2d(Eigen::Vector2d(-0.68, -1.055), Eigen::Vector2d(0.68, -0.545));
}

std::vector<TrayFootprint> others_of(const staging_test::DevLayout & layout, int skip)
{
  std::vector<TrayFootprint> out;
  for (int i = 0; i < layout.count; ++i) {
    if (i == skip) {continue;}
    const auto & p = layout.products[i];
    out.push_back(TrayFootprint{p.id, Eigen::Vector2d(p.x, p.y), p.radius});
  }
  return out;
}

bool is_front(const staging_test::DevLayout & layout, int index)
{
  const auto & me = layout.products[index];
  for (int i = 0; i < layout.count; ++i) {
    if (i != index && std::abs(layout.products[i].x - me.x) <= 0.5 * me.radius &&
      layout.products[i].y > me.y + 0.001)
    {
      return false;
    }
  }
  return true;
}

bool is_box(const staging_test::DevProduct & p)
{
  return std::string(p.id).find("box") != std::string::npos;
}

TEST(StagingGeometry, TheRequestBoundIsNinetyDegreesPerHeldCycle)
{
  const StagingConfig config;
  EXPECT_FALSE(validate_staging_request(90.0, config).has_value());
  EXPECT_FALSE(validate_staging_request(-90.0, config).has_value());
  EXPECT_FALSE(validate_staging_request(0.0, config).has_value());
  EXPECT_TRUE(validate_staging_request(90.5, config).has_value());
  EXPECT_TRUE(validate_staging_request(-120.0, config).has_value());
  EXPECT_TRUE(validate_staging_request(std::nan(""), config).has_value());
}

TEST(StagingGeometry, TheCarryIsRetractSlideAdvanceThenTurnDescendAndBackOutAlongTheTurnedApproach)
{
  const StagingConfig config;
  const auto poses = build_staging_poses(
    grasp_tool0(0.0, -0.68), tool0_from_center(), Eigen::Vector2d(0.55, -0.80), -0.55,
    -kPi / 2.0, config);
  ASSERT_TRUE(poses.has_value());
  EXPECT_NEAR(centre_of(poses->lift).z(), kGraspZ + 0.03, 1e-9);
  EXPECT_NEAR(centre_of(poses->retract).y(), -0.55, 1e-9);
  EXPECT_NEAR(centre_of(poses->retract).x(), 0.0, 1e-9);
  EXPECT_NEAR(centre_of(poses->slide).x(), 0.55, 1e-9);
  EXPECT_NEAR(centre_of(poses->slide).y(), -0.55, 1e-9);
  EXPECT_NEAR(centre_of(poses->advance).x(), 0.55, 1e-9);
  EXPECT_NEAR(centre_of(poses->advance).y(), -0.80, 1e-9);
  EXPECT_NEAR(centre_of(poses->advance).z(), kGraspZ + 0.03, 1e-9);
  EXPECT_NEAR(centre_of(poses->turned).x(), 0.55, 1e-9);
  // -90 degrees about the vertical turns the approach from -y to -x.
  EXPECT_NEAR(poses->turned_approach_xy.x(), -1.0, 1e-9);
  EXPECT_NEAR(poses->turned_approach_xy.y(), 0.0, 1e-9);
  EXPECT_NEAR(centre_of(poses->descended).z(), kGraspZ + config.base.set_down_clearance_m, 1e-9);
  // The hand backs out along its own (turned) approach, as the in-place cycle does: -90 turned the
  // approach to -x, so the retreat runs toward +x, off the tray edge.
  EXPECT_NEAR(centre_of(poses->retreat).z(), centre_of(poses->descended).z(), 1e-9);
  EXPECT_NEAR(centre_of(poses->retreat).x() - 0.55, config.retreat_m, 1e-9);
  EXPECT_NEAR(centre_of(poses->retreat).y(), -0.80, 1e-9);
  ASSERT_EQ(poses->carry_xy.size(), 4U);
  EXPECT_NEAR((poses->carry_xy.back() - Eigen::Vector2d(0.55, -0.80)).norm(), 0.0, 1e-9);
  EXPECT_NEAR(
    centre_of(poses->return_descended).z(), kGraspZ + config.base.set_down_clearance_m,
    1e-9);
  EXPECT_NEAR(centre_of(poses->return_descended).y(), -0.68, 1e-9);
}

TEST(StagingGeometry, TheAisleIsNeverCloserThanTheMinimumRetract)
{
  const StagingConfig config;
  // aisle_t -0.68 would put the slide at the grasp itself.
  const auto poses = build_staging_poses(
    grasp_tool0(0.0, -0.68), tool0_from_center(), Eigen::Vector2d(0.55, -0.80), -0.68, 0.0, config);
  ASSERT_TRUE(poses.has_value());
  EXPECT_NEAR(centre_of(poses->retract).y(), -0.68 + config.minimum_retract_m, 1e-9);
}

TEST(StagingGeometry, ATurnLegIsTheFractionOfTheTurnAtTheSpot)
{
  const StagingConfig config;
  const auto poses = build_staging_poses(
    grasp_tool0(0.0, -0.68), tool0_from_center(), Eigen::Vector2d(0.55, -0.80), -0.55,
    -kPi / 2.0, config);
  ASSERT_TRUE(poses.has_value());
  const auto half = staging_turn_pose(
    grasp_tool0(0.0, -0.68), tool0_from_center(), *poses, -kPi / 2.0, 0.5);
  ASSERT_TRUE(half.has_value());
  const Eigen::Vector3d approach = (*half * tool0_from_center()).linear().col(2);
  EXPECT_NEAR(std::atan2(approach.y(), approach.x()), -3.0 * kPi / 4.0, 1e-9);
  EXPECT_NEAR(centre_of(*half).x(), 0.55, 1e-9);
  EXPECT_NEAR(centre_of(*half).y(), -0.80, 1e-9);
}

TEST(StagingGeometry, TheHandBodyHangsBehindTheFingersAndSweepsWithTheTurn)
{
  const StagingConfig config;
  // A can column at x = 0.335 beside a strip spot at x = 0.55 (scene 948's right column).
  const std::vector<TrayFootprint> column{{"column", Eigen::Vector2d(0.335, -0.80), 0.033}};
  const Eigen::Vector2d spot(0.55, -0.80);
  const Eigen::Vector2d away(0.0, -1.0);
  // Approach toward the columns (-x): the body hangs over the tray edge.
  EXPECT_EQ(
    check_hand_clearance(spot, Eigen::Vector2d(-1.0, 0.0), column, config).verdict,
    SpotVerdict::kFree);
  // Approach toward the tray edge (+x): the body lies over the columns.
  EXPECT_EQ(
    check_hand_clearance(spot, Eigen::Vector2d(1.0, 0.0), column, config).verdict,
    SpotVerdict::kOccupied);
  // The turn from -y to -x (-90) is free; the turn to +x (+90) sweeps through it.
  EXPECT_EQ(check_hand_turn(spot, away, -kPi / 2.0, column, config).verdict, SpotVerdict::kFree);
  EXPECT_EQ(check_hand_turn(spot, away, kPi / 2.0, column, config).verdict, SpotVerdict::kOccupied);
  EXPECT_GT(check_hand_turn(spot, away, -kPi / 2.0, column, config).margin_m, 0.05);
}

TEST(StagingGeometry, TheHandBacksOutAlongItsTurnedApproachAndAProductBehindItRefusesThat)
{
  const StagingConfig config;
  const Eigen::Vector2d spot(0.55, -0.80);
  const Eigen::Vector2d turned(-1.0, 0.0);  // after -90: the retreat runs toward +x
  EXPECT_EQ(check_hand_retreat(spot, turned, {}, config).verdict, SpotVerdict::kFree);
  const std::vector<TrayFootprint> behind{{"edge", Eigen::Vector2d(0.66, -0.80), 0.033}};
  EXPECT_EQ(check_hand_retreat(spot, turned, behind, config).verdict, SpotVerdict::kOccupied);
  const std::vector<TrayFootprint> aside{{"aside", Eigen::Vector2d(0.62, -0.60), 0.033}};
  EXPECT_EQ(check_hand_retreat(spot, turned, aside, config).verdict, SpotVerdict::kFree);
}

TEST(StagingGeometry, TheSlideInTheAisleIsFreeAndASlideThroughTheFrontRowIsNot)
{
  const StagingConfig config;
  std::vector<TrayFootprint> row;
  for (const double x : {-0.335, -0.206, -0.076, 0.065, 0.206, 0.335}) {
    row.push_back(TrayFootprint{"front", Eigen::Vector2d(x, -0.68), 0.033});
  }
  const Eigen::Vector2d approach(0.0, -1.0);
  EXPECT_EQ(
    check_carry(
      {Eigen::Vector2d(0.0, -0.58), Eigen::Vector2d(0.0, -0.50), Eigen::Vector2d(0.55, -0.50),
        Eigen::Vector2d(0.55, -0.80)}, approach, 0.033, row, config).verdict, SpotVerdict::kFree);
  EXPECT_EQ(
    check_carry(
      {Eigen::Vector2d(0.0, -0.58), Eigen::Vector2d(0.0, -0.62), Eigen::Vector2d(0.55, -0.62),
        Eigen::Vector2d(0.55, -0.80)}, approach, 0.033, row, config).verdict,
    SpotVerdict::kOccupied);
}

TEST(StagingGeometry, ASurroundedProductHasNoStagingSpotAndSaysWhy)
{
  const StagingConfig config;
  std::vector<TrayFootprint> others;
  for (double x = -0.30; x <= 0.301; x += 0.10) {
    for (double y = -0.60; y >= -0.80; y -= 0.10) {
      others.push_back(TrayFootprint{"p", Eigen::Vector2d(x, y), 0.033});
    }
  }
  const Eigen::AlignedBox2d tight(Eigen::Vector2d(-0.36, -0.85), Eigen::Vector2d(0.36, -0.545));
  const auto search = choose_staging_spot(
    grasp_tool0(0.0, -0.80), tool0_from_center(), kPi / 2.0, 0.033, others, tight, config);
  EXPECT_FALSE(search.choice.has_value());
  EXPECT_FALSE(search.refusal_detail.empty());
  EXPECT_GT(search.examined, 0U);
}

// Every dev layout, every graspable front product: the spot found must be free by the stated
// margins, inside the tray, away from the original, and its carry and turn must re-check clean.
TEST(StagingGeometry, EveryChosenSpotOnTheDevLayoutsRechecksCleanAndCoverageIsReported)
{
  const StagingConfig config;
  std::size_t pairs = 0U;
  std::size_t found = 0U;
  for (const auto & layout : staging_test::kDevLayouts) {
    std::size_t layout_pairs = 0U;
    std::size_t layout_found = 0U;
    for (int i = 0; i < layout.count; ++i) {
      const auto & product = layout.products[i];
      if (is_box(product) || !is_front(layout, i)) {continue;}
      const auto others = others_of(layout, i);
      for (const double sign : {1.0, -1.0}) {
        ++layout_pairs;
        const double turn = sign * kPi / 2.0;
        const auto search = choose_staging_spot(
          grasp_tool0(product.x, product.y), tool0_from_center(), turn, product.radius, others,
          tray(), config);
        if (!search.choice) {continue;}
        ++layout_found;
        const auto & choice = *search.choice;
        EXPECT_EQ(
          check_target_spot(choice.spot_xy, product.radius, others, tray(), config.base).verdict,
          SpotVerdict::kFree) << layout.seed << " " << product.id;
        EXPECT_EQ(
          check_hand_turn(
            choice.spot_xy, choice.poses.approach_xy, turn, others, config).verdict,
          SpotVerdict::kFree) << layout.seed << " " << product.id;
        EXPECT_EQ(
          check_carry(
            choice.poses.carry_xy, choice.poses.approach_xy, product.radius, others,
            config).verdict, SpotVerdict::kFree) << layout.seed << " " << product.id;
        EXPECT_GE(
          (choice.spot_xy - Eigen::Vector2d(product.x, product.y)).norm(),
          config.minimum_spot_distance_m);
        EXPECT_GE(choice.margin_m, 0.0);
      }
    }
    std::printf(
      "seed %d: %zu of %zu (front product, +-90 turn) pairs have a staging spot\n", layout.seed,
      layout_found, layout_pairs);
    pairs += layout_pairs;
    found += layout_found;
    EXPECT_GT(layout_found, 0U) << "seed " << layout.seed << " has no staging spot at all";
  }
  std::printf("all dev layouts: %zu of %zu pairs\n", found, pairs);
  // The design bound: the strips beside the columns serve at least nine of ten requests.
  EXPECT_GE(static_cast<double>(found), 0.9 * static_cast<double>(pairs));
}

// The matching side: a -90 turn swings the approach toward -x, so the spot is on the +x side of the
// columns and a +90 turn on the -x side (scene 948, the product the first pilot-7 look wanted +90 for).
TEST(StagingGeometry, ThePositiveTurnStagesOnTheNegativeXSideAndTheNegativeTurnOnThePositiveSide)
{
  const StagingConfig config;
  const auto & layout = staging_test::kDevLayouts[0];
  ASSERT_EQ(layout.seed, 948);
  int index = -1;
  for (int i = 0; i < layout.count; ++i) {
    if (std::string(layout.products[i].id).find("stock_gen_004_01") == 0U) {index = i;}
  }
  ASSERT_GE(index, 0);
  const auto & p = layout.products[index];
  const auto others = others_of(layout, index);
  const auto positive = choose_staging_spot(
    grasp_tool0(p.x, p.y), tool0_from_center(), kPi / 2.0, p.radius, others, tray(), config);
  const auto negative = choose_staging_spot(
    grasp_tool0(p.x, p.y), tool0_from_center(), -kPi / 2.0, p.radius, others, tray(), config);
  ASSERT_TRUE(positive.choice.has_value());
  ASSERT_TRUE(negative.choice.has_value());
  EXPECT_LT(positive.choice->spot_xy.x(), -0.45);
  EXPECT_GT(negative.choice->spot_xy.x(), 0.45);
}

// CMB-117B: a pre-grasp that finds no IK branch for the chain of one spot (6 of 11 staged cycles of the full pilot)
// is retried at the next spot of a ranked list: distinct, each one passing every geometry check.
TEST(StagingGeometry, RankedCandidatesStartWithTheChoiceAreDistinctAndEachRechecksClean)
{
  const StagingConfig config;
  std::size_t pairs = 0U;
  std::size_t with_alternative = 0U;
  for (const auto & layout : staging_test::kDevLayouts) {
    for (int i = 0; i < layout.count; ++i) {
      const auto & product = layout.products[i];
      if (is_box(product) || !is_front(layout, i)) {continue;}
      const auto others = others_of(layout, i);
      for (const double sign : {1.0, -1.0}) {
        const double turn = sign * kPi / 3.0;
        const auto search = choose_staging_spot(
          grasp_tool0(product.x, product.y), tool0_from_center(), turn, product.radius, others,
          tray(), config);
        if (!search.choice) {
          EXPECT_TRUE(search.ranked.empty());
          continue;
        }
        ++pairs;
        ASSERT_FALSE(search.ranked.empty());
        EXPECT_LE(search.ranked.size(), config.candidate_count);
        EXPECT_NEAR((search.ranked.front().spot_xy - search.choice->spot_xy).norm(), 0.0, 1e-9);
        if (search.ranked.size() > 1U) {++with_alternative;}
        for (std::size_t a = 0U; a < search.ranked.size(); ++a) {
          const auto & candidate = search.ranked[a];
          EXPECT_EQ(
            check_target_spot(
              candidate.spot_xy, product.radius, others, tray(),
              config.base).verdict,
            SpotVerdict::kFree) << layout.seed << " " << product.id;
          EXPECT_EQ(
            check_hand_turn(
              candidate.spot_xy, candidate.poses.approach_xy, turn, others,
              config).verdict,
            SpotVerdict::kFree) << layout.seed << " " << product.id;
          EXPECT_EQ(
            check_carry(
              candidate.poses.carry_xy, candidate.poses.approach_xy, product.radius, others,
              config).verdict, SpotVerdict::kFree) << layout.seed << " " << product.id;
          for (std::size_t b = a + 1U; b < search.ranked.size(); ++b) {
            EXPECT_GE(
              (candidate.spot_xy - search.ranked[b].spot_xy).norm(),
              config.candidate_separation_m - 1e-9);
          }
        }
      }
    }
  }
  std::printf("at 60 degrees: %zu of %zu requests have a second spot\n", with_alternative, pairs);
  EXPECT_GT(with_alternative, pairs / 2U);
}

TEST(StagingGeometry, ACandidateCountOfOneKeepsTheSingleChoice)
{
  StagingConfig config;
  config.candidate_count = 1U;
  const auto & layout = staging_test::kDevLayouts[0];
  const auto & product = layout.products[0];
  const auto search = choose_staging_spot(
    grasp_tool0(product.x, product.y), tool0_from_center(), kPi / 3.0, product.radius,
    others_of(layout, 0), tray(), config);
  if (search.choice) {EXPECT_EQ(search.ranked.size(), 1U);}
}

// CMB-117B (supervisor decision): an unobserved tray product is an obstacle for the staging search unless the world
// state positively says it left the tray. Age alone never drops one.
TEST(StagingNeighbours, AStaleProductStaysAnObstacleAndOnlyAPositiveDepartureDropsOne)
{
  const auto entry = [](const char * id, double x) {
    StagingNeighbour n;
    n.id = id;
    n.center = Eigen::Vector2d(x, -0.7);
    n.radius_m = 0.033;
    return n;
  };
  std::vector<StagingNeighbour> entries;
  entries.push_back(entry("fresh", 0.0));
  auto stale = entry("stale", 0.1);
  stale.observation_age_s = 1.0e6;
  entries.push_back(stale);
  auto removed = entry("removed", 0.2);
  removed.removed = true;
  entries.push_back(removed);
  auto carried = entry("carried", 0.3);
  carried.carried_away = true;
  entries.push_back(carried);
  auto elsewhere = entry("elsewhere", 0.4);
  elsewhere.outside_stock_region = true;
  entries.push_back(elsewhere);
  auto reserved = entry("reserved", 0.5);
  reserved.reserved_by_other_task = true;
  entries.push_back(reserved);
  auto stale_and_lost = entry("stale_lost_but_present", 0.6);
  stale_and_lost.observation_age_s = 5.0e3;
  entries.push_back(stale_and_lost);
  const auto kept = staging_obstacles(entries);
  std::vector<std::string> ids;
  for (const auto & k : kept) {
    ids.push_back(k.id);
  }
  EXPECT_EQ(ids, (std::vector<std::string>{"fresh", "stale", "stale_lost_but_present"}));
  EXPECT_DOUBLE_EQ(kept[1].center.x(), 0.1);
  EXPECT_DOUBLE_EQ(kept[1].radius_m, 0.033);
}

// The closed hand holds the product between two fingers whose inner faces stand a little wider than it; a row mate
// behind a front product (small bottle, scene 948 006_01/006_02) that lies within 3 mm of a finger collides with it
// at the first held leg. Numbers: inner half 0.0365 m (hold joint 0.0155 on a 0.042 m gap), finger 0.018 m thick,
// 0.07 m either side of the grasp centre along the approach.
ClosedHandConfig closed_hand()
{
  ClosedHandConfig c;
  c.inner_half_m = 0.0365;
  c.thickness_m = 0.018;
  c.half_length_m = 0.07;
  c.margin_m = 0.003;
  return c;
}

TEST(ClosedHand, ARowMateWithinThreeMillimetresOfAFingerRefusesAndOneFurtherDoesNot)
{
  const Eigen::Vector2d centre(-0.076, -0.68);
  const Eigen::Vector2d approach(0.0, -1.0);
  // A small bottle (radius 0.034 m) in the column behind.
  const auto mate = [&](double dx, double dy) {
    return std::vector<TrayFootprint>{TrayFootprint{"mate", centre + Eigen::Vector2d(dx, dy),
      0.034}};
  };
  // Scene-file pose: dead behind at the packed spacing, just past the finger end: 3.8 mm from each finger.
  const auto clear = check_closed_hand(centre, approach, mate(0.0, -0.08), closed_hand());
  EXPECT_EQ(clear.verdict, SpotVerdict::kFree);
  EXPECT_NEAR(clear.margin_m, std::hypot(0.01, 0.0365) - 0.034, 1e-9);
  // Pose measured in the simulator run: 3.6 mm to the side and 0.0735 behind: the finger end is inside its edge.
  const auto simulator = check_closed_hand(centre, approach, mate(-0.0036, -0.0735), closed_hand());
  EXPECT_EQ(simulator.verdict, SpotVerdict::kOccupied);
  EXPECT_NEAR(simulator.margin_m, std::hypot(0.0035, 0.0365 - 0.0036) - 0.034, 1e-9);
  EXPECT_LT(simulator.margin_m, 0.0);
  EXPECT_NE(simulator.detail.find("mate"), std::string::npos);
  // Inside the finger length and 1 mm sideways: refused as well.
  EXPECT_EQ(
    check_closed_hand(centre, approach, mate(-0.001, -0.06), closed_hand()).verdict,
    SpotVerdict::kOccupied);
  // A looser margin accepts the 3.8 mm case, a stricter one refuses it.
  auto strict = closed_hand();
  strict.margin_m = 0.0045;
  EXPECT_EQ(
    check_closed_hand(centre, approach, mate(0.0, -0.08), strict).verdict,
    SpotVerdict::kOccupied);
  // Beyond the finger length: the hand does not reach it.
  EXPECT_EQ(
    check_closed_hand(centre, approach, mate(-0.0036, -0.2), closed_hand()).verdict,
    SpotVerdict::kFree);
  // A neighbour in the row, 0.13 m to the side, is far from both fingers.
  EXPECT_EQ(
    check_closed_hand(centre, approach, mate(0.13, 0.0), closed_hand()).verdict,
    SpotVerdict::kFree);
  // Nothing around: free.
  EXPECT_EQ(check_closed_hand(centre, approach, {}, closed_hand()).verdict, SpotVerdict::kFree);
}

// The packed columns of the eight dev scenes (cans at 0.078 m spacing, bottles at 0.08) must not all be refused: the
// check is for the millimetre cases, not for a normal queue.
TEST(ClosedHand, ThePackedColumnsOfTheDevLayoutsAreNotRefusedAsAWhole)
{
  std::size_t fronts = 0U;
  std::size_t refused = 0U;
  for (const auto & layout : staging_test::kDevLayouts) {
    for (int i = 0; i < layout.count; ++i) {
      const auto & product = layout.products[i];
      if (is_box(product) || !is_front(layout, i)) {continue;}
      ++fronts;
      // The jaws hold the product with 2.5 mm per side (gripper_geometry.yaml hold_clearance_per_side_m).
      auto config = closed_hand();
      config.inner_half_m = product.radius + 0.0025;
      const auto check = check_closed_hand(
        Eigen::Vector2d(product.x, product.y), Eigen::Vector2d(0.0, -1.0), others_of(layout, i),
        config);
      if (check.verdict != SpotVerdict::kFree) {
        ++refused;
        std::printf("  refused: seed %d %s: %s\n", layout.seed, product.id, check.detail.c_str());
      }
    }
  }
  std::printf(
    "closed hand: %zu of %zu front products refused on the dev layouts\n", refused,
    fronts);
  EXPECT_GT(fronts, 0U);
  EXPECT_LE(static_cast<double>(refused), 0.1 * static_cast<double>(fronts));
}

TEST(ClosedHand, AnUnusableApproachIsInvalidNotFree)
{
  EXPECT_EQ(
    check_closed_hand(Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero(), {}, closed_hand()).verdict,
    SpotVerdict::kInvalid);
}

// ---- CMB-117B (supervisor): a staged product never stands in a column's feed lane, ahead of its front ------------------

TEST(FeedLane, ASpotAheadOfAColumnWithinItsCorridorIsRefusedAndOneBesideOrBehindIsNot)
{
  const StagingConfig config;
  const Eigen::Vector2d toward_robot(0.0, 1.0);  // ahead = larger y
  const std::vector<TrayFootprint> column{
    TrayFootprint{"front", Eigen::Vector2d(-0.206, -0.68), 0.033},
    TrayFootprint{"second", Eigen::Vector2d(-0.206, -0.758), 0.033}};
  const double radius = 0.045;
  // The corridor is the column's footprint plus the product's own and a margin either side of the column's axis.
  const double half = 0.033 + radius + config.feed_lane_margin_m;
  // In front of the front product, beside the axis: the cycle that put 010_01 at (-0.200,-0.615) in pilot 4.
  EXPECT_EQ(
    check_feed_lanes(Eigen::Vector2d(-0.200, -0.615), radius, toward_robot, column, config).verdict,
    SpotVerdict::kOccupied);
  // Just inside and just outside the corridor edge.
  EXPECT_EQ(
    check_feed_lanes(
      Eigen::Vector2d(-0.206 + half - 0.001, -0.615), radius, toward_robot, column,
      config).verdict,
    SpotVerdict::kOccupied);
  EXPECT_EQ(
    check_feed_lanes(
      Eigen::Vector2d(-0.206 + half + 0.001, -0.615), radius, toward_robot, column,
      config).verdict,
    SpotVerdict::kFree);
  // At the strip, far to the side.
  EXPECT_EQ(
    check_feed_lanes(Eigen::Vector2d(-0.56, -0.675), radius, toward_robot, column, config).verdict,
    SpotVerdict::kFree);
  // Behind the last product of the column: not ahead of anything, the queue is not in front of it.
  EXPECT_EQ(
    check_feed_lanes(Eigen::Vector2d(-0.206, -0.95), radius, toward_robot, column, config).verdict,
    SpotVerdict::kFree);
  // The margin reported is the clearance to the corridor edge.
  const auto outside = check_feed_lanes(
    Eigen::Vector2d(-0.206 + half + 0.05, -0.615), radius,
    toward_robot, column, config);
  EXPECT_NEAR(outside.margin_m, 0.05, 1e-9);
  // Nothing around: free.
  EXPECT_EQ(
    check_feed_lanes(Eigen::Vector2d(0.0, -0.6), radius, toward_robot, {}, config).verdict,
    SpotVerdict::kFree);
}

TEST(FeedLane, EveryRankedSpotOnTheDevLayoutsStaysOutOfEveryFeedLaneAndCoverageIsReported)
{
  const StagingConfig config;
  std::size_t pairs = 0U;
  std::size_t found = 0U;
  for (const auto & layout : staging_test::kDevLayouts) {
    for (int i = 0; i < layout.count; ++i) {
      const auto & product = layout.products[i];
      if (is_box(product) || !is_front(layout, i)) {continue;}
      const auto others = others_of(layout, i);
      for (const double sign : {1.0, -1.0}) {
        ++pairs;
        const auto search = choose_staging_spot(
          grasp_tool0(product.x, product.y), tool0_from_center(), sign * kPi / 3.0, product.radius,
          others,
          tray(), config);
        if (!search.choice) {continue;}
        ++found;
        for (const auto & candidate : search.ranked) {
          EXPECT_EQ(
            check_feed_lanes(
              candidate.spot_xy, product.radius, Eigen::Vector2d(0.0, 1.0), others,
              config).verdict,
            SpotVerdict::kFree) << layout.seed << " " << product.id;
        }
      }
    }
  }
  std::printf(
    "feed lanes kept free: %zu of %zu (front product, +-60 turn) requests still have a staging spot\n",
    found, pairs);
  EXPECT_GT(found, pairs / 2U);
}

// ---- the aisle carry margin ----------------------------------------------------------------------------------

TEST(StagingGeometry, TheAisleKeepsFourCentimetresBetweenTheFingerTipsAndTheFrontMostProduct)
{
  const StagingConfig config;
  EXPECT_DOUBLE_EQ(config.aisle_clearance_m, 0.04);
  const std::vector<TrayFootprint> row{
    TrayFootprint{"a", Eigen::Vector2d(-0.206, -0.68), 0.033},
    TrayFootprint{"b", Eigen::Vector2d(0.065, -0.68), 0.045}};
  const auto search = choose_staging_spot(
    grasp_tool0(-0.076, -0.68), tool0_from_center(), kPi / 3.0, 0.034, row, tray(), config);
  ASSERT_TRUE(search.choice.has_value());
  // The aisle line is at least the front-most product's far side, the finger half-length and the clearance away.
  const double needed = -0.68 + 0.045 + config.base.finger_half_length_m + 0.04;
  EXPECT_GE(search.choice->aisle_t, needed - 1e-9);
}

// ---- products the world state does not track are still obstacles (replan, defect E) -----------------------------

TEST(DeclaredNeighbours, OnlyTheDeclaredProductsTheWorldStateDoesNotCarryAreAddedAndNoneIsAgedOut)
{
  const std::vector<DeclaredProductFootprint> declared{
    DeclaredProductFootprint{"sim:a", Eigen::Vector2d(-0.47, -0.68), 0.038, true},
    DeclaredProductFootprint{"sim:b", Eigen::Vector2d(0.10, -0.68), 0.033, true},
    DeclaredProductFootprint{"sim:lane", Eigen::Vector2d(0.2, -0.20), 0.033, false}};
  const auto extra = untracked_declared_neighbours(declared, {"sim:b"});
  ASSERT_EQ(extra.size(), 2U);  // b is tracked (the snapshot carries it); the lane product is returned but flagged
  EXPECT_EQ(extra[0].id, "sim:a");
  EXPECT_DOUBLE_EQ(extra[0].radius_m, 0.038);
  EXPECT_TRUE(extra[1].outside_stock_region);
  // They enter staging_obstacles like any unobserved neighbour: kept, whatever the clock says.
  const auto kept = staging_obstacles(extra);
  ASSERT_EQ(kept.size(), 1U);
  EXPECT_EQ(kept[0].id, "sim:a");
}

TEST(
  DeclaredNeighbours,
  TheSpotSeedTwoNineFiveTwoChoseBesideTheNeverAdmittedBoxIsRefusedOnceTheBoxIsAnObstacle)
{
  const StagingConfig config;
  const staging_test::DevLayout * layout = nullptr;
  for (const auto & l : staging_test::kDevLayouts) {
    if (l.seed == 952) {layout = &l;}
  }
  ASSERT_NE(layout, nullptr);
  int self = -1;
  std::vector<TrayFootprint> world_view;  // what the world state knew in the run: no box of the first column
  std::vector<DeclaredProductFootprint> declared;
  for (int i = 0; i < layout->count; ++i) {
    const auto & p = layout->products[i];
    if (std::string(p.id) == "stock_gen_003_01") {self = i; continue;}
    const std::string pid(p.id);
    if (pid.find("_018_") != std::string::npos || pid.find("_019_") != std::string::npos) {  // the boxes of the scene: GEN-018 / GEN-019, which perception never admitted in the run
      declared.push_back(DeclaredProductFootprint{p.id, Eigen::Vector2d(p.x, p.y), p.radius, true});
      continue;
    }
    world_view.push_back(TrayFootprint{p.id, Eigen::Vector2d(p.x, p.y), p.radius});
  }
  ASSERT_GE(self, 0);
  const Eigen::Vector2d spot(-0.580, -0.635);
  const auto grasp = grasp_tool0(layout->products[self].x, layout->products[self].y);
  // Without the box the spot passes every geometric check (this is what the simulator run did).
  const auto blind = evaluate_staging_spot(
    grasp, tool0_from_center(), spot, -kPi / 3.0, 0.033, world_view, tray(), config,
    config.base.product_gap_m);
  // With the box as an obstacle it is refused: the open fingers would overlap it.
  auto aware_view = world_view;
  for (const auto & o : staging_obstacles(untracked_declared_neighbours(declared, {}))) {
    aware_view.push_back(o);
  }
  const auto aware = evaluate_staging_spot(
    grasp, tool0_from_center(), spot, -kPi / 3.0, 0.033, aware_view, tray(), config,
    config.base.product_gap_m);
  EXPECT_TRUE(blind.has_value());
  EXPECT_FALSE(aware.has_value());
}

// ---- the transfer grasp: refuse before moving when the closed hand overlaps a neighbour (the held product, replan) ---------

TEST(
  TransferClosedHand,
  Seed963TheObservedRowMateBehindOverlapsTheFingerAndIsRefusedWhileTheTruePosesClear)
{
  const Eigen::Vector2d approach(0.0, -1.0);
  // As the world state held them in the run (observation error of a few mm): 004_02 and the can behind it.
  const std::vector<TrayFootprint> observed{TrayFootprint{"004_03", Eigen::Vector2d(-0.482, -0.833),
      0.033}};
  const auto bad = check_transfer_closed_hand(
    Eigen::Vector2d(-0.478, -0.757), approach, 0.033,
    observed);
  EXPECT_EQ(bad.verdict, SpotVerdict::kOccupied);
  EXPECT_LT(bad.margin_m, 0.0);
  EXPECT_NEAR(bad.margin_m, -0.0009, 0.0003);
  // The true poses of the scene: 3.4 mm of clearance, the hand fits.
  const std::vector<TrayFootprint> truth{TrayFootprint{"004_03", Eigen::Vector2d(-0.4795, -0.836),
      0.033}};
  const auto ok = check_transfer_closed_hand(
    Eigen::Vector2d(-0.4795, -0.758), approach, 0.033,
    truth);
  EXPECT_EQ(ok.verdict, SpotVerdict::kFree);
  EXPECT_GT(ok.margin_m, 0.003);
}

TEST(TransferClosedHand, Seed957TheCanBehindTouchingTheModelFingerAtZeroGapIsRefused)
{
  const std::vector<TrayFootprint> observed{TrayFootprint{"007_02", Eigen::Vector2d(0.274, -0.761),
      0.034}};
  const auto verdict = check_transfer_closed_hand(
    Eigen::Vector2d(0.278, -0.681),
    Eigen::Vector2d(0.0, -1.0), 0.034, observed);
  EXPECT_NEAR(verdict.margin_m, 0.0, 1e-4);
  EXPECT_EQ(verdict.verdict, SpotVerdict::kOccupied);
  EXPECT_DOUBLE_EQ(kTransferClosedHandMarginM, kClosedHandMarginM);  // one constant for staged turns and transfers
}

TEST(
  TransferClosedHand,
  Seed963SecondRerunTheGraspThatPassedAtOneMillimetreAndTouchedAtTheRetractIsRefusedByTheDocumentedMargin)
{
  // 002_02 held at x = 0.0688 when the grasp was generated (0.0700 in the scene at the retract), 002_03 behind it at 0.066:
  // a model gap of +1.2 mm at generation, about 0 at the scene's poses: the contact of the held record.
  const std::vector<TrayFootprint> observed{TrayFootprint{"002_03", Eigen::Vector2d(0.066, -0.837),
      0.033}};
  const auto at_generation = check_transfer_closed_hand(
    Eigen::Vector2d(0.0688, -0.757),
    Eigen::Vector2d(0.0, -1.0), 0.033, observed);
  EXPECT_NEAR(at_generation.margin_m, 0.0012, 0.0004);
  EXPECT_EQ(at_generation.verdict, SpotVerdict::kOccupied);
  const auto at_retract = check_transfer_closed_hand(
    Eigen::Vector2d(0.0700, -0.757),
    Eigen::Vector2d(0.0, -1.0), 0.033, observed);
  EXPECT_NEAR(at_retract.margin_m, 0.0, 0.0004);
}

// The cost of the margin on the dev layouts, printed for the record: nominal poses, and every pose jittered by up to
// +-1.5 mm in x and y (the flicker between snapshots seen in the held record).
TEST(TransferClosedHand, TheCostOfTheMarginOnTheDevFrontsAtNominalPosesAndUnderPoseJitter)
{
  std::srand(20261121);
  const double jitter = 0.0015;
  const int trials = 400;
  int fronts = 0;
  int nominal_refused = 0;
  long jitter_total = 0;
  long jitter_refused = 0;
  int fronts_mostly_refused = 0;
  const Eigen::Vector2d dirs[] = {{0.0, -1.0}, {0.0, 1.0}, {1.0, 0.0}, {-1.0, 0.0}};
  int per_dir_refused[4] = {0, 0, 0, 0};
  const auto unit = [] {return 2.0 * static_cast<double>(std::rand()) / RAND_MAX - 1.0;};
  for (const auto & layout : staging_test::kDevLayouts) {
    for (int i = 0; i < layout.count; ++i) {
      if (!is_front(
          layout,
          i) || std::string(layout.products[i].id).find("_018_") != std::string::npos) {continue;}
      ++fronts;
      const auto & p = layout.products[i];
      if (check_transfer_closed_hand(
          Eigen::Vector2d(p.x, p.y), dirs[0], p.radius,
          others_of(layout, i)).verdict !=
        SpotVerdict::kFree)
      {
        ++nominal_refused;
      }
      for (int d = 0; d < 4; ++d) {
        if (check_transfer_closed_hand(
            Eigen::Vector2d(p.x, p.y), dirs[d], p.radius,
            others_of(layout, i)).verdict !=
          SpotVerdict::kFree)
        {
          ++per_dir_refused[d];
        }
      }
      int refused = 0;
      for (int t = 0; t < trials; ++t) {
        auto others = others_of(layout, i);
        for (auto & o : others) {
          o.center += Eigen::Vector2d(jitter * unit(), jitter * unit());
        }
        const Eigen::Vector2d centre(p.x + jitter * unit(), p.y + jitter * unit());
        if (check_transfer_closed_hand(
            centre, dirs[0], p.radius,
            others).verdict != SpotVerdict::kFree) {++refused;}
      }
      jitter_total += trials;
      jitter_refused += refused;
      if (refused * 2 > trials) {++fronts_mostly_refused;}
    }
  }
  std::printf(
    "transfer closed hand, margin %.1f mm: %d fronts; nominal robot-side approach refused %d (%.1f %%); "
    "refused by direction (-y,+y,+x,-x): %d %d %d %d; under +-1.5 mm jitter: %.1f %% of trials refused, %d fronts refused in "
    "more than half of the trials\n",
    kTransferClosedHandMarginM * 1000.0, fronts, nominal_refused, 100.0 * nominal_refused / fronts,
    per_dir_refused[0],
    per_dir_refused[1], per_dir_refused[2], per_dir_refused[3],
    100.0 * static_cast<double>(jitter_refused) / jitter_total,
    fronts_mostly_refused);
  EXPECT_GT(fronts, 50);
  EXPECT_LE(100.0 * nominal_refused / fronts, 15.0);  // the stop condition of the order
}

TEST(TransferClosedHand, EveryFrontOfTheDevLayoutsAtItsNominalPoseIsGraspableFromTheRobotSide)
{
  int checked = 0;
  int refused = 0;
  for (const auto & layout : staging_test::kDevLayouts) {
    for (int i = 0; i < layout.count; ++i) {
      if (!is_front(
          layout,
          i) || std::string(layout.products[i].id).find("_018_") != std::string::npos) {continue;}
      const auto & p = layout.products[i];
      ++checked;
      const auto verdict = check_transfer_closed_hand(
        Eigen::Vector2d(p.x, p.y), Eigen::Vector2d(0.0, -1.0), p.radius, others_of(layout, i));
      if (verdict.verdict != SpotVerdict::kFree) {++refused;}
    }
  }
  std::printf("transfer closed hand at nominal poses: %d fronts, %d refused\n", checked, refused);
  EXPECT_GT(checked, 50);
  EXPECT_EQ(refused, 0);
}

// ---- the closed-hand margin is one documented constant ---------------------------------------------------------

TEST(ClosedHand, TheMarginIsTheDocumentedThreeMillimetresAndTheBandBelowItIsCountedOnTheDevLayouts)
{
  EXPECT_DOUBLE_EQ(kClosedHandMarginM, 0.003);
  EXPECT_DOUBLE_EQ(ClosedHandConfig{}.margin_m, kClosedHandMarginM);
  std::size_t fronts = 0U;
  std::size_t refused_at_3mm = 0U;
  std::size_t refused_at_2_5mm = 0U;
  std::size_t band = 0U;  // refused by 3 mm but not by 2.5 mm: the 2.5-3 mm cases
  for (const auto & layout : staging_test::kDevLayouts) {
    for (int i = 0; i < layout.count; ++i) {
      const auto & product = layout.products[i];
      if (is_box(product) || !is_front(layout, i)) {continue;}
      ++fronts;
      auto config = ClosedHandConfig{};
      config.inner_half_m = product.radius + 0.0025;
      const auto others = others_of(layout, i);
      const auto at3 = check_closed_hand(
        Eigen::Vector2d(product.x, product.y), Eigen::Vector2d(0.0, -1.0), others, config);
      config.margin_m = 0.0025;
      const auto at25 = check_closed_hand(
        Eigen::Vector2d(product.x, product.y), Eigen::Vector2d(0.0, -1.0), others, config);
      if (at3.verdict != SpotVerdict::kFree) {++refused_at_3mm;}
      if (at25.verdict != SpotVerdict::kFree) {++refused_at_2_5mm;}
      if (at3.verdict != SpotVerdict::kFree && at25.verdict == SpotVerdict::kFree) {++band;}
    }
  }
  std::printf(
    "closed hand on the dev layouts: %zu fronts, refused at 3 mm %zu, at 2.5 mm %zu, in the 2.5-3 mm band %zu\n",
    fronts, refused_at_3mm, refused_at_2_5mm, band);
  EXPECT_GE(refused_at_3mm, refused_at_2_5mm);
  EXPECT_EQ(band, refused_at_3mm - refused_at_2_5mm);
}

// ---- CMB-117B: a staged product is put back where it stood, so the strips do not fill up ---------------------------

TEST(ReturnToSlot, ThePlaceItStoodInIsFreeToReturnToOnlyWhileNothingElseTakesIt)
{
  const StagingConfig config;
  // A column of cans at the packed spacing; the product that stood at the front is on the strip.
  const std::vector<TrayFootprint> column{
    TrayFootprint{"second", Eigen::Vector2d(-0.206, -0.758), 0.033},
    TrayFootprint{"third", Eigen::Vector2d(-0.206, -0.836), 0.033},
    TrayFootprint{"neighbour", Eigen::Vector2d(-0.076, -0.68), 0.034}};
  const Eigen::Vector2d slot(-0.206, -0.68);
  const auto back = evaluate_staging_spot(
    grasp_tool0(-0.54, -0.695), tool0_from_center(), slot, 0.0, 0.033, column, tray(), config,
    config.return_gap_m);
  ASSERT_TRUE(back.has_value());
  EXPECT_NEAR((back->spot_xy - slot).norm(), 0.0, 1e-9);
  // The poses end at the slot, unturned, with the same legs as a carry.
  EXPECT_NEAR((back->poses.spot_xy - slot).norm(), 0.0, 1e-9);
  EXPECT_NEAR(
    (back->poses.turned.translation() - back->poses.advance.translation()).norm(), 0.0,
    1e-9);
  // The packed second product sits 12 mm from the slot's footprint: the ordinary 3 cm gap would refuse it, the return does not.
  EXPECT_FALSE(
    evaluate_staging_spot(
      grasp_tool0(-0.54, -0.695), tool0_from_center(), slot, 0.0, 0.033, column, tray(), config,
      config.base.product_gap_m).has_value());
  // Another product standing in the slot refuses the return.
  auto taken = column;
  taken.push_back(TrayFootprint{"intruder", Eigen::Vector2d(-0.2, -0.675), 0.033});
  EXPECT_FALSE(
    evaluate_staging_spot(
      grasp_tool0(-0.54, -0.695), tool0_from_center(), slot, 0.0, 0.033, taken, tray(), config,
      config.return_gap_m).has_value());
  // Nor may the slot be outside the tray.
  EXPECT_FALSE(
    evaluate_staging_spot(
      grasp_tool0(-0.54, -0.695), tool0_from_center(), Eigen::Vector2d(-0.9, -0.68), 0.0, 0.033,
      column, tray(),
      config, config.return_gap_m).has_value());
}

TEST(ReturnToSlot, EveryProductStagedOnTheDevLayoutsCanBePutBackAndTheReplayIsReported)
{
  const StagingConfig config;
  std::size_t staged = 0U;
  std::size_t returned = 0U;
  for (const auto & layout : staging_test::kDevLayouts) {
    std::size_t layout_staged = 0U;
    std::size_t layout_returned = 0U;
    for (int i = 0; i < layout.count; ++i) {
      const auto & product = layout.products[i];
      if (is_box(product) || !is_front(layout, i)) {continue;}
      const auto others = others_of(layout, i);
      for (const double sign : {1.0, -1.0}) {
        const auto out = choose_staging_spot(
          grasp_tool0(product.x, product.y), tool0_from_center(), sign * kPi / 3.0, product.radius,
          others,
          tray(), config);
        if (!out.choice) {continue;}
        ++layout_staged;
        // The product now stands at the spot; the others are where they were. Put it back.
        const auto back = evaluate_staging_spot(
          grasp_tool0(out.choice->spot_xy.x(), out.choice->spot_xy.y()), tool0_from_center(),
          Eigen::Vector2d(product.x, product.y), 0.0, product.radius, others, tray(), config,
          config.return_gap_m);
        if (back) {
          ++layout_returned;
          EXPECT_NEAR((back->spot_xy - Eigen::Vector2d(product.x, product.y)).norm(), 0.0, 1e-9);
        } else {
          // Which check refuses (printed so the loss is attributable).
          const Eigen::Vector2d slot(product.x, product.y);
          auto base = config.base;
          base.product_gap_m = config.return_gap_m;
          const auto foot = check_target_spot(slot, product.radius, others, tray(), base);
          const auto lane = check_feed_lanes(
            slot, product.radius, Eigen::Vector2d(0.0, 1.0),
            others, config, 0.02);
          const auto hand = check_hand_turn(slot, Eigen::Vector2d(0.0, -1.0), 0.0, others, config);
          std::printf(
            "  not returnable: seed %d %s sign %+.0f: footprint %s (%.4f), feed lane %s, hand %s (%.4f)\n",
            layout.seed, product.id, sign, foot.verdict == SpotVerdict::kFree ? "ok" : "REFUSED",
            foot.margin_m,
            lane.verdict == SpotVerdict::kFree ? "ok" : "REFUSED",
            hand.verdict == SpotVerdict::kFree ? "ok" : "REFUSED",
            hand.margin_m);
        }
      }
    }
    std::printf(
      "seed %d: %zu staged (front product, +-60) requests, %zu of them can be put back\n",
      layout.seed, layout_staged, layout_returned);
    staged += layout_staged;
    returned += layout_returned;
  }
  std::printf("all dev layouts: %zu staged, %zu can be put back\n", staged, returned);
  EXPECT_GE(static_cast<double>(returned), 0.9 * static_cast<double>(staged));
}

}  // namespace
}  // namespace restocker_task_executor
