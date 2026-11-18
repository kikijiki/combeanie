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
  EXPECT_NEAR(centre_of(poses->return_descended).z(), kGraspZ + config.base.set_down_clearance_m, 1e-9);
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
        Eigen::Vector2d(0.55, -0.80)}, approach, 0.033, row, config).verdict, SpotVerdict::kOccupied);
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
            check_target_spot(candidate.spot_xy, product.radius, others, tray(), config.base).verdict,
            SpotVerdict::kFree) << layout.seed << " " << product.id;
          EXPECT_EQ(
            check_hand_turn(candidate.spot_xy, candidate.poses.approach_xy, turn, others, config).verdict,
            SpotVerdict::kFree) << layout.seed << " " << product.id;
          EXPECT_EQ(
            check_carry(
              candidate.poses.carry_xy, candidate.poses.approach_xy, product.radius, others,
              config).verdict, SpotVerdict::kFree) << layout.seed << " " << product.id;
          for (std::size_t b = a + 1U; b < search.ranked.size(); ++b) {
            EXPECT_GE(
              (candidate.spot_xy - search.ranked[b].spot_xy).norm(), config.candidate_separation_m - 1e-9);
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

}  // namespace
}  // namespace restocker_task_executor
