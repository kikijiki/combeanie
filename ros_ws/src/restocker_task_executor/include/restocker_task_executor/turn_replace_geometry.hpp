// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#pragma once

#include <Eigen/Geometry>

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace restocker_task_executor
{

// CMB-126: the passive surface a cycle sets the product down on. The numeric values are the
// action's SURFACE_* constants; the tray is the shipped cycle and the default.
enum class TurnReplaceSurface : std::uint8_t
{
  kTray = 0,
  kInspectionStation = 1,
  kDiscard = 2,
};

[[nodiscard]] const char * to_string(TurnReplaceSurface surface) noexcept;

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

  // ---- CMB-126: fixed surfaces -----------------------------------------------------------------
  // The surface this config places on. kTray reproduces the shipped cycle exactly.
  TurnReplaceSurface surface{TurnReplaceSurface::kTray};
  // The placement centre in the planning frame (x, y). Unset keeps the shipped forward carry
  // (`forward_m` along the grasp's retract direction). Set for a fixed surface: the horizontal
  // carry goes from the grasp to this point (the pad or the box interior centre from config),
  // and `forward_m` is 0.
  std::optional<Eigen::Vector2d> set_down_target_xy;
  // The grasp-centre z the product has when its base stands on the target support, before the
  // set-down clearance. Unset keeps the shipped behaviour: the grasp's own z.
  std::optional<double> set_down_base_z_m;
  // The product's footprint keeps this much from the pad face (station) or from the box's inner
  // wall (discard).
  double surface_edge_margin_m{0.01};
  // The discard descent stops with the product's base this far above the box rim, so the release
  // is a drop into a bin and not a set-down on a surface.
  double discard_drop_clearance_m{0.02};
  // CMB-126: the discard carry retracts this far along the grasp's approach before it slides
  // sideways to the box. A lateral line straight from the grasp sweeps the closed fingers through
  // the product, which the pre-grasp continuation still holds in the planning scene; the retract
  // clears the fingers first (0.12 m leaves 17 mm past a 0.033 m product and a 0.07 m finger).
  double discard_carry_retract_m{0.12};
  // CMB-126: use the same retract -> slide -> advance carry for a station cycle (a place from the
  // tray and a turn on the pad). A station place's long lateral carry and a turn's few-millimetre
  // correction both sweep the closed fingers through the still-scene product otherwise.
  bool carry_via_retract{false};
  // A station place crosses the tray row to the pad, where a 0.29 m bottle stands taller than the
  // pad-referenced carry. The lift is raised to at least this grasp-centre z (planning frame), so
  // the held product's base clears every catalogue product on the way.
  std::optional<double> minimum_carry_z_m;
};

// A refusal detail, or nullopt when the request is within bounds. Refused: a non-finite or too
// large turn (the reach rule makes about 90 degrees the most one cycle can do, and the pilot
// bound is 45), a forward distance outside [minimum, maximum]. The configuration's surface
// decides the forward minimum (0 on a fixed surface, the shipped 2 cm on the tray) and refuses a
// turn on the discard surface, which is not turned any further.
[[nodiscard]] std::optional<std::string> validate_turn_request(
  double turn_deg, double forward_m, const TurnReplaceGeometryConfig & config);

// The same, with the surface named explicitly (the caller may override the config's).
[[nodiscard]] std::optional<std::string> validate_turn_request(
  double turn_deg, double forward_m, const TurnReplaceGeometryConfig & config,
  TurnReplaceSurface surface);

struct TurnReplacePoses
{
  // All tool0 poses in the planning frame.
  Eigen::Isometry3d grasp{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d lift{Eigen::Isometry3d::Identity()};
  // CMB-126 discard only: the carry is retract (toward the robot) -> slide (lateral) -> advance
  // (onto the target), so the pre-grasp proof does not sweep the closed fingers through the
  // product. Tray and station leave these at identity and use `forward` alone.
  Eigen::Isometry3d carry_retract{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d carry_slide{Eigen::Isometry3d::Identity()};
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
// the axis of rotation and its footprint does not change. CMB-126: `config.set_down_target_xy`
// replaces the forward carry with a carry to that point, `config.set_down_base_z_m` replaces the
// grasp's own z as the set-down base, and on the discard surface the carry is
// carry_retract -> carry_slide -> forward (retract before the lateral move, so the continuation
// proof does not sweep the closed fingers through the still-scene product), the descent stops
// discard_drop_clearance_m above the support, and the retreat is pure +Z (the turned-approach
// retreat would drag the open jaws through a wall). Nullopt when the grasp is not a horizontal
// side grasp or any input is not finite.
[[nodiscard]] std::optional<TurnReplacePoses> build_turn_replace_poses(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, double turn_rad,
  const TurnReplaceGeometryConfig & config);

// CMB-126: rebuild the legs after the source product was re-measured between the pre-grasp proof
// and the approach. `translation` is the product's displacement in the planning frame; the grasp
// orientation, the target surface and the set-down z are unchanged. Nullopt when the displacement
// is not finite or the shifted legs cannot be built.
[[nodiscard]] std::optional<TurnReplacePoses> refresh_turn_replace_poses(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, const Eigen::Vector3d & translation,
  double turn_rad, const TurnReplaceGeometryConfig & config);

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

// CMB-126: a product the world state carries in a lane is not a tray or pad occupant, whatever its
// last observed pose. A placement commits the lane membership before the next lane look refreshes
// the pose, so the object can still carry its old pad/tray pose for a while; the lane membership is
// authoritative. Removes every footprint whose source id is in `lane_member_ids`.
[[nodiscard]] std::vector<TrayFootprint> without_lane_members(
  const std::vector<TrayFootprint> & footprints, const std::set<std::string> & lane_member_ids);

// CMB-126: the inspection station. The footprint must stand inside the pad face with
// surface_edge_margin_m (10 mm) to its edge, and the pad must be empty: no tracked product other
// than the one in hand may stand on or overlap it (`others` must already exclude the held
// product). There is no product-gap check (a pad has no neighbours) and no feed-lane check (a pad
// is not a tray column); clearances to fixed structure are the planning scene's business.
[[nodiscard]] SpotCheck check_station_spot(
  const Eigen::Vector2d & target_xy, double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & pad_bounds, const TurnReplaceGeometryConfig & config);

// CMB-126: the discard box. The footprint must stand inside the open inner cavity with
// surface_edge_margin_m (10 mm) of clear wall around it. No occupancy check: a bin fills.
[[nodiscard]] SpotCheck check_discard_spot(
  const Eigen::Vector2d & target_xy, double radius_m, const Eigen::AlignedBox2d & cavity_bounds,
  const TurnReplaceGeometryConfig & config);

// The surface-aware set-down check for a built set of legs: the shipped tray check (footprint,
// finger and feed free) for kTray, the pad-empty/edge rule for the station, the wall rule for the
// discard box. `surface_bounds` is the tray's usable AABB, the pad face or the box cavity.
[[nodiscard]] SpotCheck check_target_surface(
  const TurnReplacePoses & poses, double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & surface_bounds, const TurnReplaceGeometryConfig & config);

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


// ---- CMB-117B staging: carry a front product to a free spot of the tray, turn it there, set it down --
//
// The in-place cycle has no room at the front row and turns at most 45 degrees. Staging carries the product
// out of its column along the open aisle in front of the front row (retract toward the robot, slide
// across, advance into a free area), turns it by up to kStagingMaximumTurnDeg about the vertical axis
// through the grasp centre, and sets it down. The hand body (not only the fingers) sweeps with the
// turn, so a spot is only usable for the yaw window of the turn it is chosen for.
struct StagingConfig
{
  TurnReplaceGeometryConfig base;
  // The most one held cycle turns: the hand body leaves about this much of a yaw window beside the columns.
  double maximum_turn_deg{90.0};
  // The straight rise that unloads the base, as in the in-place cycle.
  double lift_m{0.03};
  // The retract that clears the column (the executor's own grasp retract distance).
  double minimum_retract_m{0.12};
  // The aisle line keeps this much between the fingers' leading tips and the nearest tray product.
  // 4 cm since pilot 3 (the planned carry passed the front row at about 1.5-2 cm and three unhandled products moved
  // 2-17 cm; STAGING_DISPLACEMENT.md).
  double aisle_clearance_m{0.04};
  // A staged product keeps this much beyond the sum of the radii from the axis of every column it would stand ahead of
  // (the feed lane: the queue rule of task_selection looks at the same x +- r/2, this corridor is wider on purpose).
  double feed_lane_margin_m{0.02};
  // Putting a staged product back into the slot it stood in: a packed column keeps 12 mm between cans and none
  // between the large bottles (the dev layouts overlap their catalogue footprints by up to 2.4 mm), so the gap to the
  // other products is this, not the 3 cm of a free set-down; an intruder in the slot is still refused (its centre
  // stands millimetres from the slot's).
  double return_gap_m{-0.003};
  // The withdrawal after the release: back along the turned approach with the jaws open, as the in-place
  // cycle's retreat does (the gate found that a straight rise of 0.20 m stops at 73 percent at the right strip).
  double retreat_m{0.18};
  // The hand body behind the grasp centre: along the approach from near to far, and its radius. Covers the gripper
  // body (gripper_geometry.yaml: 0.16 x 0.11 x 0.07 at 0.07-0.14 behind the centre) and the wrist behind it.
  double hand_body_near_m{0.07};
  double hand_body_far_m{0.21};
  double hand_body_radius_m{0.08};
  double hand_clearance_m{0.01};
  // The start of the retract is the normal grasp retract (a column mate may stand close behind the
  // product): carry samples are checked from this distance along the carry on.
  double carry_skip_m{0.08};
  // The held product keeps at least this gap from any other along the carry.
  double carry_gap_m{0.01};
  double sample_step_m{0.01};
  double yaw_sample_deg{5.0};
  // The spot must be at least this far from the original pose.
  double minimum_spot_distance_m{0.15};
  double search_step_m{0.02};
  // The ranked alternatives the search returns (the best first): the executor tries the next one when the planner
  // finds no IK branch that proves the carry and the turn of a spot. Distinct means at least this far apart.
  std::size_t candidate_count{3U};
  double candidate_separation_m{0.10};
};

[[nodiscard]] std::optional<std::string> validate_staging_request(
  double turn_deg, const StagingConfig & config);

struct StagingPoses
{
  // tool0 poses in the planning frame. The carry legs keep the grasp's orientation; every leg is a straight line.
  Eigen::Isometry3d grasp{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d lift{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d retract{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d slide{Eigen::Isometry3d::Identity()};
  // Over the spot, still unturned and lifted.
  Eigen::Isometry3d advance{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d turned{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d descended{Eigen::Isometry3d::Identity()};
  // Back along the turned approach from the set-down.
  Eigen::Isometry3d retreat{Eigen::Isometry3d::Identity()};
  // The failure ladder returns the product the way it came: un-turn, back along the carry, down.
  Eigen::Isometry3d return_descended{Eigen::Isometry3d::Identity()};
  // The grasp centre's planar waypoints: original, retract end, slide end, spot.
  std::vector<Eigen::Vector2d> carry_xy;
  Eigen::Vector2d original_xy{Eigen::Vector2d::Zero()};
  Eigen::Vector2d spot_xy{Eigen::Vector2d::Zero()};
  // The approach direction (planar) before and after the turn.
  Eigen::Vector2d approach_xy{Eigen::Vector2d::UnitX()};
  Eigen::Vector2d turned_approach_xy{Eigen::Vector2d::UnitX()};
};

// Legs for carrying the product held at `world_from_grasp_tool0` to `spot_xy`. `aisle_t` is the
// coordinate along "toward the robot" (the grasp's retract direction) the slide runs at; it is
// raised to at least the minimum retract. Nullopt when the grasp is not a horizontal side grasp or an input is not finite.
[[nodiscard]] std::optional<StagingPoses> build_staging_poses(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, const Eigen::Vector2d & spot_xy,
  double aisle_t, double turn_rad, const StagingConfig & config);

// The turned pose after `fraction` of the turn: for the 15 degree legs of the executor.
[[nodiscard]] std::optional<Eigen::Isometry3d> staging_turn_pose(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, const StagingPoses & poses, double turn_rad,
  double fraction);

// The hand at `centre` with approach `approach_xy`: the open fingers and the body behind them, with
// the clearance every other product must keep from them.
[[nodiscard]] SpotCheck check_hand_clearance(
  const Eigen::Vector2d & centre, const Eigen::Vector2d & approach_xy,
  const std::vector<TrayFootprint> & others, const StagingConfig & config);

// The hand over a turn: at every yaw sample from the unturned approach to the turned one.
[[nodiscard]] SpotCheck check_hand_turn(
  const Eigen::Vector2d & centre, const Eigen::Vector2d & approach_xy, double turn_rad,
  const std::vector<TrayFootprint> & others, const StagingConfig & config);

// The withdrawal: the open hand backs out along its turned approach by retreat_m; the staged product is not an
// obstacle (the jaws straddle it), every other product keeps the hand clearance along the way.
[[nodiscard]] SpotCheck check_hand_retreat(
  const Eigen::Vector2d & centre, const Eigen::Vector2d & turned_approach_xy,
  const std::vector<TrayFootprint> & others, const StagingConfig & config);

// The carry: sampled along the straight legs of `carry_xy`, the unturned hand and the held product keep their clearance
// (the first carry_skip_m of the retract is the executor's ordinary grasp retract and is not checked).
[[nodiscard]] SpotCheck check_carry(
  const std::vector<Eigen::Vector2d> & carry_xy, const Eigen::Vector2d & approach_xy,
  double radius_m, const std::vector<TrayFootprint> & others, const StagingConfig & config);

struct StagingChoice
{
  Eigen::Vector2d spot_xy{Eigen::Vector2d::Zero()};
  double aisle_t{0.0};
  // Smallest margin over the spot, the turn and the carry.
  double margin_m{0.0};
  StagingPoses poses;
};

struct StagingSearch
{
  std::optional<StagingChoice> choice;
  // The best candidates in rank order, at most candidate_count and at least candidate_separation_m apart; the first is `choice`.
  std::vector<StagingChoice> ranked;
  // Candidates examined, and how many each check refused (for the refusal detail and the gate record).
  std::size_t examined{0U};
  std::size_t refused_spot{0U};
  std::size_t refused_feed{0U};
  std::size_t refused_turn{0U};
  std::size_t refused_carry{0U};
  std::string refusal_detail;
};

// The staging spot for a held-to-be-turned product: the candidate on a search_step_m grid over the
// tray bounds with the largest margin (capped at 0.15 m so that a roomy spot is not preferred
// to a near one without need) and, among equals, the shortest carry. Pure geometry.
[[nodiscard]] StagingSearch choose_staging_spot(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, double turn_rad, double radius_m,
  const std::vector<TrayFootprint> & others, const Eigen::AlignedBox2d & tray_bounds,
  const StagingConfig & config);

// A spot ahead of a column (nearer the robot than a product of it, along `toward_robot_xy`) within its corridor blocks
// that column's feed: the product behind it could no longer be nominated. Refused. Margin: the smallest distance
// beyond the corridor edge of the columns it stands ahead of (infinite when it is ahead of none). Products whose axis
// lies within `own_lane_tolerance_m` of the spot's own are its column mates (the slot a product is put back into is ahead
// of the products behind it by definition) and are not a lane it blocks.
[[nodiscard]] SpotCheck check_feed_lanes(
  const Eigen::Vector2d & spot_xy, double radius_m, const Eigen::Vector2d & toward_robot_xy,
  const std::vector<TrayFootprint> & others, const StagingConfig & config,
  double own_lane_tolerance_m = 0.0);

// ---- CMB-117B: the neighbours of a staged cycle, and the closed hand at the grasp ------------------------------------
//
// The in-place cycle ignores a tray entry no look has refreshed for 90 s (the ghost of a product the campaign carried
// away). A staged cycle carries the product across the tray and sweeps the hand around it, so an unobserved product is
// an OBSTACLE for the staging search unless the world state positively says it left the tray: removed, carried away
// (attached), reserved by another task, or standing outside the stock region. Age alone never drops one.
struct StagingNeighbour
{
  std::string id;
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  double radius_m{0.0};
  // Seconds since the last observation: reported, never a reason to drop the entry.
  double observation_age_s{0.0};
  bool removed{false};
  bool carried_away{false};
  bool reserved_by_other_task{false};
  bool outside_stock_region{false};
};

[[nodiscard]] std::vector<TrayFootprint> staging_obstacles(
  const std::vector<StagingNeighbour> & entries);

// A scenario-declared product (the planning scene carries it as `restocker/declared/<id>` until world state tracks it).
// The search must keep clear of it exactly as MoveIt does: a box perception never admitted is invisible in the world
// state snapshot but is a collision object of the scene (CMB-117B, seed 952: an open finger struck declared 018_01).
struct DeclaredProductFootprint
{
  std::string id;
  Eigen::Vector2d center{Eigen::Vector2d::Zero()};
  double radius_m{0.0};
  bool inside_stock_region{true};
};

// The declared products the world state does not carry (`tracked_ids` are the snapshot's source ids), as staging
// neighbours: obstacles, never aged out (no observation exists to age). One outside the stock region is not a tray
// product and is left out.
[[nodiscard]] std::vector<StagingNeighbour> untracked_declared_neighbours(
  const std::vector<DeclaredProductFootprint> & declared,
  const std::set<std::string> & tracked_ids);

// The closed hand at the grasp: two fingers whose inner faces stand inner_half_m either side of the product's axis,
// thickness_m thick, half_length_m either side of the grasp centre along the approach. A tray product nearer than
// margin_m to a finger refuses the cycle before anything moves (the closed finger touches it at the first held leg).
// The margin the closed hand keeps from every other tray product (supervisor, CMB-117B: 3 mm, not to be changed to make
// a pilot pass). A packed column puts the row mate behind a front product 3.6-4.4 mm from a finger; 2.5-3 mm cases are
// refused; the number of those on the dev layouts is printed by test_staging_geometry (STAGING_PILOT5.md).
inline constexpr double kClosedHandMarginM = 0.003;

struct ClosedHandConfig
{
  double inner_half_m{0.0365};
  double thickness_m{0.018};
  double half_length_m{0.07};
  double margin_m{kClosedHandMarginM};
};

[[nodiscard]] SpotCheck check_closed_hand(
  const Eigen::Vector2d & centre, const Eigen::Vector2d & approach_xy,
  const std::vector<TrayFootprint> & others, const ClosedHandConfig & config);

// A TRANSFER grasp closes the same hand on a tray product, so the same overlap decides whether the planning scene sees the
// held pose in collision: a retract that starts in collision latches the coordinator with the product in the hand
// (CMB-117B: seed 963 observed 004_03 0.9 mm inside the finger; seed 957 attempt 3 at +0.004 mm; seed 963 second rerun
// 002_03 at +1.2 mm at generation and about 0 at the scene's poses, the pose of the grasped can flickering 1.2 mm between
// snapshots against a nominal clearance of 3.4 mm). The margin is the one documented constant of the closed hand,
// kClosedHandMarginM (3 mm), the same as the staged turns use: one source, no second number. Dev-layout cost: see
// test_staging_geometry (TheCostOfTheMarginOnTheDevFrontsAtNominalPosesAndUnderPoseJitter).
inline constexpr double kTransferClosedHandMarginM = kClosedHandMarginM;

[[nodiscard]] SpotCheck check_transfer_closed_hand(
  const Eigen::Vector2d & product_xy, const Eigen::Vector2d & approach_xy, double product_radius_m,
  const std::vector<TrayFootprint> & others);

// The staging legs from the grasp to a GIVEN spot (the slot a staged product is returned to, turn 0, or any forced spot),
// with the same checks as the search: the footprint at `product_gap_m` from every other product, the feed lanes, the hand
// over the turn, the withdrawal and the carry. Nullopt when any of them refuses or the poses cannot be built.
[[nodiscard]] std::optional<StagingChoice> evaluate_staging_spot(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, const Eigen::Vector2d & spot_xy,
  double turn_rad,
  double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & tray_bounds,
  const StagingConfig & config, double product_gap_m);

// A tray entry that no look has refreshed for longer than `max_age_s` is not evidence of what is
// standing there now (a product the campaign already carried away keeps its old tray pose in the
// world state). It must not block a set-down spot. A non-positive bound keeps every entry.
[[nodiscard]] bool neighbour_is_fresh(
  double observation_age_s, double max_age_s) noexcept;

[[nodiscard]] const char * to_string(SpotVerdict verdict) noexcept;

}  // namespace restocker_task_executor
