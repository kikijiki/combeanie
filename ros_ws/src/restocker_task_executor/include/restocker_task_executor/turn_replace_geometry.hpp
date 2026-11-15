// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#pragma once

#include <Eigen/Geometry>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace restocker_task_executor
{

// Numbers of the turn-and-replace cycle (CMB-124 step 1). Every one is a bound, not a tuning.
struct TurnReplaceGeometryConfig
{
  // Straight rise that unloads the product's base from the tray before it moves sideways. Also the
  // most a release in the failure ladder can drop the product.
  double lift_m{0.03};
  // How far toward the robot the product is carried before it is turned. The Tier 0 and Tier 1
  // pilots found that a turn in place is blocked by the packed neighbours at any angle (the jaws
  // pass between them with about a millimetre to spare) and that 8 cm of free tray ahead of a front
  // product is enough for plus or minus 45 degrees.
  double forward_m{0.08};
  double minimum_forward_m{0.02};
  double maximum_forward_m{0.10};
  // Held above the support by this much at the end of the descent, as the lane insert does
  // (placement.insertion_floor_clearance_m): the weld release drops it the last two millimetres.
  double set_down_clearance_m{0.002};
  double retreat_m{0.18};
  double maximum_turn_deg{45.0};
  // The product's whole footprint must keep this much from the tray's usable edge.
  double edge_margin_m{0.02};
  // The target footprint must keep this gap from every other tray product's footprint: wider
  // than a finger is thick, so the jaws can pass beside a neighbour.
  double product_gap_m{0.03};
  // CMB-117B: the carry direction, counter-clockwise from "toward the robot" seen from above. Zero
  // is the pilot's straight carry; the executor tries others when the straight spot is refused.
  double carry_heading_deg{0.0};
  // CMB-117B: the open fingers at the release (gripper_geometry.yaml: finger 0.035 x 0.018 x 0.14,
  // origins +-0.03 from the axis, the release opens each joint to 0.032): the finger box is centred on
  // the grasp centre, so it reaches finger_half_length_m ahead of it and as far behind along the
  // approach, between finger_inner_half_m and finger_outer_half_m to either side. Turned with the gripper, they sweep sideways: a row mate that clears the straight
  // jaws is struck by turned ones. Other products must keep finger_clearance_m from them.
  double finger_half_length_m{0.07};
  double finger_inner_half_m{0.053};
  double finger_outer_half_m{0.071};
  double finger_clearance_m{0.01};
};

// A refusal detail, or nullopt when the request is within bounds. Refused: a non-finite or too
// large turn (the reach rule makes about 90 degrees the most one cycle can do, and the pilot
// bound is 45), a forward distance outside [minimum, maximum].
[[nodiscard]] std::optional<std::string> validate_turn_request(
  double turn_deg, double forward_m, const TurnReplaceGeometryConfig & config);

struct TurnReplacePoses
{
  // All tool0 poses in the planning frame.
  Eigen::Isometry3d grasp{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d lift{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d forward{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d turned{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d descended{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d retreat{Eigen::Isometry3d::Identity()};
  // The failure ladder: back over the original spot, down, and out.
  Eigen::Isometry3d return_over{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d return_descended{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d return_retreat{Eigen::Isometry3d::Identity()};
  // Where the product's axis stands before and after, in the plane.
  // The gripper's approach direction at the set-down, in the plane (from the robot toward the tray).
  Eigen::Vector2d set_down_approach_xy{Eigen::Vector2d::UnitX()};
  Eigen::Vector2d original_xy{Eigen::Vector2d::Zero()};
  Eigen::Vector2d target_xy{Eigen::Vector2d::Zero()};
};

// Builds the legs from the grasp the executor already generated and verified for this product.
// "Toward the robot" is the retract direction of that grasp (minus its horizontal approach axis).
// The turn is about the vertical axis through the grasp centre, so the held product's own axis is
// the axis of rotation and its footprint does not change. Nullopt when the grasp is not a
// horizontal side grasp or any input is not finite.
[[nodiscard]] std::optional<TurnReplacePoses> build_turn_replace_poses(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, double turn_rad,
  const TurnReplaceGeometryConfig & config);

struct TrayFootprint
{
  std::string id;
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  double radius_m{0.0};
};

enum class SpotVerdict : std::uint8_t
{
  kFree,
  kOccupied,
  kEdgeMargin,
  kInvalid,
};

struct SpotCheck
{
  SpotVerdict verdict{SpotVerdict::kInvalid};
  // Smallest margin found: the gap to the nearest other product, or to the nearest edge.
  double margin_m{0.0};
  std::string detail;
};

// Is the target footprint free of every other tray product and inside the tray's usable bounds
// (planning-frame AABB, x/y) with the configured margins? `others` must not contain the product
// being moved.
[[nodiscard]] SpotCheck check_target_spot(
  const Eigen::Vector2d & target_xy, double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & tray_bounds, const TurnReplaceGeometryConfig & config);

// Do the open fingers, turned with the gripper, keep their clearance from every other product?
[[nodiscard]] SpotCheck check_finger_clearance(
  const Eigen::Vector2d & target_xy, const Eigen::Vector2d & approach_xy, double radius_m,
  const std::vector<TrayFootprint> & others, const TurnReplaceGeometryConfig & config);

// The footprint check and the finger check together, for a built set of legs.
[[nodiscard]] SpotCheck check_set_down(
  const TurnReplacePoses & poses, double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & tray_bounds, const TurnReplaceGeometryConfig & config);

struct SetDownChoice
{
  double forward_m{0.0};
  double heading_deg{0.0};
  SpotCheck spot;
  TurnReplacePoses poses;
};

struct SetDownSearch
{
  std::optional<SetDownChoice> choice;
  // When no candidate is free: why the straight, longest candidate was refused.
  std::string refusal_detail;
};

// CMB-117B: the set-down spot of a turn-and-replace. Tries the straight carry at the preferred
// forward distance first, then shorter distances, then carry headings of +-35 degrees, and takes the first candidate whose footprint is free of the others and inside the tray
// margins. Preference order: the longest distance, then the smallest heading. Pure geometry.
[[nodiscard]] SetDownSearch choose_set_down(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, double turn_rad, double preferred_forward_m,
  double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & tray_bounds, const TurnReplaceGeometryConfig & config);

// A tray entry that no look has refreshed for longer than `max_age_s` is not evidence of what is
// standing there now (a product the campaign already carried away keeps its old tray pose in the
// world state). It must not block a set-down spot. A non-positive bound keeps every entry.
[[nodiscard]] bool neighbour_is_fresh(
  double observation_age_s, double max_age_s) noexcept;

[[nodiscard]] const char * to_string(SpotVerdict verdict) noexcept;

}  // namespace restocker_task_executor
