// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#include "restocker_task_executor/turn_replace_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace restocker_task_executor
{

namespace
{

[[nodiscard]] bool finite_pose(const Eigen::Isometry3d & pose)
{
  return pose.matrix().allFinite();
}

}  // namespace

std::optional<std::string> validate_turn_request(
  double turn_deg, double forward_m, const TurnReplaceGeometryConfig & config)
{
  if (!std::isfinite(turn_deg) || !std::isfinite(forward_m)) {
    return "turn and forward distance must be finite";
  }
  // A small epsilon so exactly 45 degrees passes the floating point round trip through radians.
  if (std::abs(turn_deg) > config.maximum_turn_deg + 1.0e-9) {
    std::ostringstream out;
    out << "turn of " << turn_deg << " deg exceeds the " << config.maximum_turn_deg
        << " deg limit of one cycle";
    return out.str();
  }
  if (forward_m < config.minimum_forward_m || forward_m > config.maximum_forward_m) {
    std::ostringstream out;
    out << "forward distance " << forward_m << " m is outside [" << config.minimum_forward_m << ", "
        << config.maximum_forward_m << "] m";
    return out.str();
  }
  return std::nullopt;
}

std::optional<TurnReplacePoses> build_turn_replace_poses(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, double turn_rad,
  const TurnReplaceGeometryConfig & config)
{
  if (!finite_pose(world_from_grasp_tool0) || !finite_pose(tool0_from_grasp_center) ||
    !std::isfinite(turn_rad))
  {
    return std::nullopt;
  }
  const Eigen::Isometry3d grasp_center = world_from_grasp_tool0 * tool0_from_grasp_center;
  const Eigen::Vector3d approach = grasp_center.linear().col(2);
  // A side grasp: the approach is horizontal. Anything else is not what this cycle is built for.
  if (std::abs(approach.z()) > 1.0e-3) {
    return std::nullopt;
  }
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d toward_robot =
    Eigen::AngleAxisd(config.carry_heading_deg * 3.14159265358979323846 / 180.0, up) *
    (-Eigen::Vector3d(approach.x(), approach.y(), 0.0).normalized());
  const Eigen::Isometry3d center_from_tool0 = tool0_from_grasp_center.inverse();

  TurnReplacePoses poses;
  poses.grasp = world_from_grasp_tool0;

  const auto at = [&](const Eigen::Isometry3d & center_pose) {
      return Eigen::Isometry3d(center_pose * center_from_tool0);
    };
  const auto shifted = [&](const Eigen::Isometry3d & pose, const Eigen::Vector3d & delta) {
      Eigen::Isometry3d moved = pose;
      moved.translation() += delta;
      return moved;
    };

  const Eigen::Isometry3d lifted_center = shifted(grasp_center, config.lift_m * up);
  poses.lift = at(lifted_center);
  const Eigen::Isometry3d forward_center =
    shifted(lifted_center, config.forward_m * toward_robot);
  poses.forward = at(forward_center);

  // Turn about the vertical axis through the grasp centre.
  Eigen::Isometry3d turned_center = forward_center;
  turned_center.linear() = Eigen::AngleAxisd(turn_rad, up).toRotationMatrix() *
    forward_center.linear();
  poses.turned = at(turned_center);

  const Eigen::Isometry3d set_down_center =
    shifted(turned_center, (config.set_down_clearance_m - config.lift_m) * up);
  poses.descended = at(set_down_center);
  const Eigen::Vector3d turned_approach = turned_center.linear().col(2);
  poses.retreat = shifted(poses.descended, -config.retreat_m * turned_approach);

  poses.return_over = poses.lift;
  poses.return_descended = shifted(poses.grasp, config.set_down_clearance_m * up);
  poses.return_retreat = shifted(poses.return_descended, -config.retreat_m * approach);

  poses.set_down_approach_xy = Eigen::Vector2d(turned_approach.x(), turned_approach.y()).normalized();
  poses.original_xy = grasp_center.translation().head<2>();
  poses.target_xy = forward_center.translation().head<2>();
  const bool all_finite = finite_pose(poses.lift) && finite_pose(poses.forward) &&
    finite_pose(poses.turned) && finite_pose(poses.descended) && finite_pose(poses.retreat) &&
    finite_pose(poses.return_descended) && finite_pose(poses.return_retreat);
  if (!all_finite) {
    return std::nullopt;
  }
  return poses;
}

SpotCheck check_target_spot(
  const Eigen::Vector2d & target_xy, double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & tray_bounds, const TurnReplaceGeometryConfig & config)
{
  SpotCheck check;
  if (!target_xy.allFinite() || !std::isfinite(radius_m) || radius_m <= 0.0 ||
    tray_bounds.isEmpty() || !tray_bounds.min().allFinite() || !tray_bounds.max().allFinite())
  {
    check.verdict = SpotVerdict::kInvalid;
    check.detail = "target spot, product radius or tray bounds are not usable";
    return check;
  }
  double nearest_edge = std::numeric_limits<double>::infinity();
  nearest_edge = std::min(nearest_edge, target_xy.x() - radius_m - tray_bounds.min().x());
  nearest_edge = std::min(nearest_edge, tray_bounds.max().x() - (target_xy.x() + radius_m));
  nearest_edge = std::min(nearest_edge, target_xy.y() - radius_m - tray_bounds.min().y());
  nearest_edge = std::min(nearest_edge, tray_bounds.max().y() - (target_xy.y() + radius_m));
  if (nearest_edge < config.edge_margin_m) {
    check.verdict = SpotVerdict::kEdgeMargin;
    check.margin_m = nearest_edge;
    std::ostringstream out;
    out << "target spot keeps " << nearest_edge << " m to the tray edge, less than the "
        << config.edge_margin_m << " m required";
    check.detail = out.str();
    return check;
  }
  double nearest_gap = std::numeric_limits<double>::infinity();
  std::string nearest_id;
  for (const auto & other : others) {
    const double gap = (target_xy - other.center).norm() - radius_m - other.radius_m;
    if (gap < nearest_gap) {
      nearest_gap = gap;
      nearest_id = other.id;
    }
  }
  if (nearest_gap < config.product_gap_m) {
    check.verdict = SpotVerdict::kOccupied;
    check.margin_m = nearest_gap;
    std::ostringstream out;
    out << "target spot is " << nearest_gap << " m from tray product " << nearest_id
        << ", less than the " << config.product_gap_m << " m required";
    check.detail = out.str();
    return check;
  }
  check.verdict = SpotVerdict::kFree;
  check.margin_m = std::min(nearest_edge, nearest_gap);
  return check;
}

SpotCheck check_finger_clearance(
  const Eigen::Vector2d & target_xy, const Eigen::Vector2d & approach_xy, double radius_m,
  const std::vector<TrayFootprint> & others, const TurnReplaceGeometryConfig & config)
{
  SpotCheck check;
  if (!target_xy.allFinite() || !approach_xy.allFinite() || approach_xy.norm() < 1e-9) {
    check.verdict = SpotVerdict::kInvalid;
    check.detail = "target spot or approach direction not usable for the finger check";
    return check;
  }
  (void)radius_m;
  const Eigen::Vector2d approach = approach_xy.normalized();
  const Eigen::Vector2d lateral(-approach.y(), approach.x());
  double nearest = std::numeric_limits<double>::infinity();
  std::string nearest_id;
  for (const auto & other : others) {
    const Eigen::Vector2d d = other.center - target_xy;
    const double s = d.dot(approach);
    const double l = std::abs(d.dot(lateral));
    // The fingers occupy s in [-half_length, +half_length] (box centred on the grasp centre) and |l| in [inner, outer] (the pads add millimetres,
    // inside the clearance).
    const double ds = std::max({-config.finger_half_length_m - s, 0.0, s - config.finger_half_length_m});
    const double dl = std::max({config.finger_inner_half_m - l, 0.0, l - config.finger_outer_half_m});
    const double gap = std::hypot(ds, dl) - other.radius_m;
    if (gap < nearest) {
      nearest = gap;
      nearest_id = other.id;
    }
  }
  check.margin_m = nearest;
  if (nearest < config.finger_clearance_m) {
    check.verdict = SpotVerdict::kOccupied;
    std::ostringstream out;
    out << "the open fingers at the set-down would be " << nearest << " m from tray product "
        << nearest_id << ", less than the " << config.finger_clearance_m << " m required";
    check.detail = out.str();
    return check;
  }
  check.verdict = SpotVerdict::kFree;
  return check;
}

SpotCheck check_set_down(
  const TurnReplacePoses & poses, double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & tray_bounds, const TurnReplaceGeometryConfig & config)
{
  auto spot = check_target_spot(poses.target_xy, radius_m, others, tray_bounds, config);
  if (spot.verdict != SpotVerdict::kFree) {
    return spot;
  }
  auto fingers = check_finger_clearance(
    poses.target_xy, poses.set_down_approach_xy, radius_m, others, config);
  if (fingers.verdict != SpotVerdict::kFree) {
    return fingers;
  }
  spot.margin_m = std::min(spot.margin_m, fingers.margin_m);
  return spot;
}

SetDownSearch choose_set_down(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, double turn_rad, double preferred_forward_m,
  double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & tray_bounds, const TurnReplaceGeometryConfig & config)
{
  SetDownSearch search;
  std::vector<double> forwards;
  for (const double factor : {1.0, 0.75, 0.5}) {
    const double forward = std::max(preferred_forward_m * factor, config.minimum_forward_m);
    if (forward <= config.maximum_forward_m && forwards.end() ==
      std::find_if(forwards.begin(), forwards.end(), [&](double f) {return std::abs(f - forward) < 1e-9;}))
    {
      forwards.push_back(forward);
    }
  }
  bool first = true;
  for (const double forward : forwards) {
    for (const double heading : {0.0, 35.0, -35.0}) {
      auto candidate_config = config;
      candidate_config.forward_m = forward;
      candidate_config.carry_heading_deg = heading;
      const auto poses = build_turn_replace_poses(
        world_from_grasp_tool0, tool0_from_grasp_center, turn_rad, candidate_config);
      if (!poses) {
        search.refusal_detail = "the turn legs could not be derived from the grasp";
        return search;
      }
      const auto spot = check_set_down(*poses, radius_m, others, tray_bounds, config);
      if (first) {
        search.refusal_detail = spot.detail;
        first = false;
      }
      if (spot.verdict == SpotVerdict::kFree) {
        search.choice = SetDownChoice{forward, heading, spot, *poses};
        search.refusal_detail.clear();
        return search;
      }
    }
  }
  search.refusal_detail += " (no shorter or angled set-down spot is free either)";
  return search;
}

bool neighbour_is_fresh(double observation_age_s, double max_age_s) noexcept
{
  if (!(max_age_s > 0.0)) {
    return true;
  }
  return std::isfinite(observation_age_s) && observation_age_s <= max_age_s;
}

const char * to_string(SpotVerdict verdict) noexcept
{
  switch (verdict) {
    case SpotVerdict::kFree: return "free";
    case SpotVerdict::kOccupied: return "occupied";
    case SpotVerdict::kEdgeMargin: return "edge_margin";
    case SpotVerdict::kInvalid: return "invalid";
  }
  return "unknown";
}

}  // namespace restocker_task_executor
