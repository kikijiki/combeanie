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

const char * to_string(TurnReplaceSurface surface) noexcept
{
  switch (surface) {
    case TurnReplaceSurface::kTray: return "tray";
    case TurnReplaceSurface::kInspectionStation: return "inspection_station";
    case TurnReplaceSurface::kDiscard: return "discard";
  }
  return "unknown";
}

std::optional<std::string> validate_turn_request(
  double turn_deg, double forward_m, const TurnReplaceGeometryConfig & config)
{
  return validate_turn_request(turn_deg, forward_m, config, config.surface);
}

std::optional<std::string> validate_turn_request(
  double turn_deg, double forward_m, const TurnReplaceGeometryConfig & config,
  TurnReplaceSurface surface)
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
  if (surface == TurnReplaceSurface::kDiscard && std::abs(turn_deg) > 1.0e-9) {
    std::ostringstream out;
    out << "the discard surface is not turned (got " << turn_deg << " deg)";
    return out.str();
  }
  // A fixed surface is turned in place: the target is its centre from config, and a minimum
  // forward carry would walk the product off the pad or into a wall one step at a time.
  const double minimum_forward =
    surface == TurnReplaceSurface::kTray ? config.minimum_forward_m : 0.0;
  if (forward_m < minimum_forward || forward_m > config.maximum_forward_m) {
    std::ostringstream out;
    out << "forward distance " << forward_m << " m is outside [" << minimum_forward << ", "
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
    !std::isfinite(turn_rad) ||
    (config.set_down_target_xy && !config.set_down_target_xy->allFinite()) ||
    (config.set_down_base_z_m && !std::isfinite(*config.set_down_base_z_m)))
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

  Eigen::Isometry3d lifted_center = shifted(grasp_center, config.lift_m * up);
  if (config.set_down_base_z_m) {
    // A fixed surface may stand above the product's current support (the pad is 18 cm above the
    // tray). The carry must rise over it before it moves sideways; otherwise the descent to the
    // set-down would be an upward move through the pad.
    const double carry_z = *config.set_down_base_z_m + config.lift_m;
    if (lifted_center.translation().z() < carry_z) {
      lifted_center.translation().z() = carry_z;
    }
  }
  if (config.minimum_carry_z_m) {
    // A station place crosses tall tray products (the 0.29 m bottle); raise the carry over them.
    if (lifted_center.translation().z() < *config.minimum_carry_z_m) {
      lifted_center.translation().z() = *config.minimum_carry_z_m;
    }
  }
  poses.lift = at(lifted_center);
  // A fixed surface's centre is carried to directly; the tray keeps the forward carry.
  Eigen::Isometry3d forward_center = lifted_center;
  if (config.set_down_target_xy) {
    forward_center.translation().head<2>() = *config.set_down_target_xy;
  } else {
    forward_center = shifted(lifted_center, config.forward_m * toward_robot);
  }
  if (config.surface == TurnReplaceSurface::kDiscard || config.carry_via_retract) {
    // A lateral line straight from the grasp sweeps the closed fingers through the product, which
    // the pre-grasp continuation still holds in the planning scene. Retract along the approach
    // first, then slide, then advance onto the target (the staged carry's order).
    const Eigen::Vector2d p0 = lifted_center.translation().head<2>();
    const Eigen::Vector2d target_xy = forward_center.translation().head<2>();
    const Eigen::Vector2d toward(toward_robot.x(), toward_robot.y());
    const Eigen::Vector2d lateral(-toward.y(), toward.x());
    const double t0 = p0.dot(toward);
    const double t_target = target_xy.dot(toward);
    const double t1 = std::max(t0 + config.discard_carry_retract_m, t_target);
    const Eigen::Vector2d retract_xy = p0 + toward * (t1 - t0);
    const Eigen::Vector2d slide_xy =
      retract_xy + lateral * (target_xy.dot(lateral) - p0.dot(lateral));
    const auto at_xy = [&](const Eigen::Vector2d & xy) {
        Eigen::Isometry3d centre = lifted_center;
        centre.translation().head<2>() = xy;
        return centre;
      };
    poses.carry_retract = at(at_xy(retract_xy));
    poses.carry_slide = at(at_xy(slide_xy));
    forward_center = at_xy(target_xy);
  }
  poses.forward = at(forward_center);

  // Turn about the vertical axis through the grasp centre.
  Eigen::Isometry3d turned_center = forward_center;
  turned_center.linear() = Eigen::AngleAxisd(turn_rad, up).toRotationMatrix() *
    forward_center.linear();
  poses.turned = at(turned_center);

  const double set_down_clearance = config.surface == TurnReplaceSurface::kDiscard ?
    config.discard_drop_clearance_m : config.set_down_clearance_m;
  Eigen::Isometry3d set_down_center;
  if (config.surface == TurnReplaceSurface::kTray && !config.set_down_base_z_m) {
    // The shipped tray arithmetic, unchanged bit for bit.
    set_down_center = shifted(turned_center, (config.set_down_clearance_m - config.lift_m) * up);
  } else {
    set_down_center = turned_center;
    set_down_center.translation().z() =
      config.set_down_base_z_m.value_or(grasp_center.translation().z()) + set_down_clearance;
  }
  poses.descended = at(set_down_center);
  const Eigen::Vector3d turned_approach = turned_center.linear().col(2);
  poses.retreat = config.surface == TurnReplaceSurface::kDiscard ?
    shifted(poses.descended, config.retreat_m * up) :
    shifted(poses.descended, -config.retreat_m * turned_approach);

  poses.return_over = poses.lift;
  poses.return_descended = shifted(poses.grasp, config.set_down_clearance_m * up);
  poses.return_retreat = shifted(poses.return_descended, -config.retreat_m * approach);

  poses.set_down_approach_xy = Eigen::Vector2d(turned_approach.x(), turned_approach.y()).normalized();
  poses.original_xy = grasp_center.translation().head<2>();
  poses.target_xy = forward_center.translation().head<2>();
  const bool all_finite = finite_pose(poses.lift) && finite_pose(poses.carry_retract) &&
    finite_pose(poses.carry_slide) && finite_pose(poses.forward) &&
    finite_pose(poses.turned) && finite_pose(poses.descended) && finite_pose(poses.retreat) &&
    finite_pose(poses.return_descended) && finite_pose(poses.return_retreat);
  if (!all_finite) {
    return std::nullopt;
  }
  return poses;
}

std::optional<TurnReplacePoses> refresh_turn_replace_poses(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, const Eigen::Vector3d & translation,
  double turn_rad, const TurnReplaceGeometryConfig & config)
{
  if (!translation.allFinite()) {
    return std::nullopt;
  }
  Eigen::Isometry3d shifted = world_from_grasp_tool0;
  shifted.translation() += translation;
  return build_turn_replace_poses(shifted, tool0_from_grasp_center, turn_rad, config);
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

namespace
{

// The smallest distance from the footprint's edge to any face of a rectangular surface.
[[nodiscard]] double nearest_surface_edge(
  const Eigen::Vector2d & target_xy, double radius_m, const Eigen::AlignedBox2d & bounds)
{
  double nearest = std::numeric_limits<double>::infinity();
  nearest = std::min(nearest, target_xy.x() - radius_m - bounds.min().x());
  nearest = std::min(nearest, bounds.max().x() - (target_xy.x() + radius_m));
  nearest = std::min(nearest, target_xy.y() - radius_m - bounds.min().y());
  nearest = std::min(nearest, bounds.max().y() - (target_xy.y() + radius_m));
  return nearest;
}

[[nodiscard]] bool usable_surface(
  const Eigen::Vector2d & target_xy, double radius_m, const Eigen::AlignedBox2d & bounds)
{
  return target_xy.allFinite() && std::isfinite(radius_m) && radius_m > 0.0 &&
         !bounds.isEmpty() && bounds.min().allFinite() && bounds.max().allFinite();
}

}  // namespace

std::vector<TrayFootprint> without_lane_members(
  const std::vector<TrayFootprint> & footprints, const std::set<std::string> & lane_member_ids)
{
  std::vector<TrayFootprint> kept;
  kept.reserve(footprints.size());
  for (const auto & footprint : footprints) {
    if (lane_member_ids.count(footprint.id) == 0U) {
      kept.push_back(footprint);
    }
  }
  return kept;
}

SpotCheck check_station_spot(
  const Eigen::Vector2d & target_xy, double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & pad_bounds, const TurnReplaceGeometryConfig & config)
{
  SpotCheck check;
  if (!usable_surface(target_xy, radius_m, pad_bounds)) {
    check.verdict = SpotVerdict::kInvalid;
    check.detail = "target spot, product radius or pad bounds are not usable";
    return check;
  }
  const double nearest_edge = nearest_surface_edge(target_xy, radius_m, pad_bounds);
  if (nearest_edge < config.surface_edge_margin_m) {
    check.verdict = SpotVerdict::kEdgeMargin;
    check.margin_m = nearest_edge;
    std::ostringstream out;
    out << "target spot keeps " << nearest_edge << " m to the pad edge, less than the "
        << config.surface_edge_margin_m << " m required";
    check.detail = out.str();
    return check;
  }
  // A pad is always empty: no product other than the one in hand may stand on or overlap it. A
  // product merely near the pad is not an obstacle (there is no neighbour gap rule on a pad).
  double nearest_object = std::numeric_limits<double>::infinity();
  std::string nearest_id;
  for (const auto & other : others) {
    const Eigen::Vector2d clamped =
      other.center.cwiseMax(pad_bounds.min()).cwiseMin(pad_bounds.max());
    const double gap = (other.center - clamped).norm() - other.radius_m;
    if (gap < nearest_object) {
      nearest_object = gap;
      nearest_id = other.id;
    }
  }
  if (nearest_object < 0.0) {
    check.verdict = SpotVerdict::kOccupied;
    check.margin_m = nearest_object;
    std::ostringstream out;
    out << "the pad is not empty: product " << nearest_id << " overlaps it by "
        << -nearest_object << " m";
    check.detail = out.str();
    return check;
  }
  check.verdict = SpotVerdict::kFree;
  check.margin_m = std::min(nearest_edge, nearest_object);
  return check;
}

SpotCheck check_discard_spot(
  const Eigen::Vector2d & target_xy, double radius_m, const Eigen::AlignedBox2d & cavity_bounds,
  const TurnReplaceGeometryConfig & config)
{
  SpotCheck check;
  if (!usable_surface(target_xy, radius_m, cavity_bounds)) {
    check.verdict = SpotVerdict::kInvalid;
    check.detail = "target spot, product radius or discard cavity bounds are not usable";
    return check;
  }
  const double nearest_edge = nearest_surface_edge(target_xy, radius_m, cavity_bounds);
  if (nearest_edge < config.surface_edge_margin_m) {
    check.verdict = SpotVerdict::kEdgeMargin;
    check.margin_m = nearest_edge;
    std::ostringstream out;
    out << "target spot keeps " << nearest_edge << " m to the discard box wall, less than the "
        << config.surface_edge_margin_m << " m required";
    check.detail = out.str();
    return check;
  }
  // A bin fills, so there is no occupancy rule: only the wall clearance decides.
  check.verdict = SpotVerdict::kFree;
  check.margin_m = nearest_edge;
  return check;
}

SpotCheck check_target_surface(
  const TurnReplacePoses & poses, double radius_m, const std::vector<TrayFootprint> & others,
  const Eigen::AlignedBox2d & surface_bounds, const TurnReplaceGeometryConfig & config)
{
  switch (config.surface) {
    case TurnReplaceSurface::kTray:
      return check_set_down(poses, radius_m, others, surface_bounds, config);
    case TurnReplaceSurface::kInspectionStation:
      return check_station_spot(poses.target_xy, radius_m, others, surface_bounds, config);
    case TurnReplaceSurface::kDiscard:
      return check_discard_spot(poses.target_xy, radius_m, surface_bounds, config);
  }
  SpotCheck check;
  check.verdict = SpotVerdict::kInvalid;
  check.detail = "unknown target surface";
  return check;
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

// ---- CMB-117B staging ---------------------------------------------------------------------------------

namespace
{

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

[[nodiscard]] Eigen::Vector2d rotate_planar(const Eigen::Vector2d & v, double angle_rad)
{
  const double c = std::cos(angle_rad);
  const double s = std::sin(angle_rad);
  return Eigen::Vector2d(c * v.x() - s * v.y(), s * v.x() + c * v.y());
}

[[nodiscard]] double distance_to_segment(
  const Eigen::Vector2d & p, const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  const Eigen::Vector2d ab = b - a;
  const double length2 = ab.squaredNorm();
  const double t = length2 < 1e-12 ? 0.0 : std::clamp((p - a).dot(ab) / length2, 0.0, 1.0);
  return (a + t * ab - p).norm();
}

}  // namespace

std::optional<std::string> validate_staging_request(double turn_deg, const StagingConfig & config)
{
  if (!std::isfinite(turn_deg)) {
    return "the staging turn must be finite";
  }
  if (std::abs(turn_deg) > config.maximum_turn_deg + 1.0e-9) {
    std::ostringstream out;
    out << "staging turn of " << turn_deg << " deg exceeds the " << config.maximum_turn_deg
        << " deg limit of one held cycle";
    return out.str();
  }
  return std::nullopt;
}

std::optional<StagingPoses> build_staging_poses(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, const Eigen::Vector2d & spot_xy,
  double aisle_t, double turn_rad, const StagingConfig & config)
{
  if (!finite_pose(world_from_grasp_tool0) || !finite_pose(tool0_from_grasp_center) ||
    !spot_xy.allFinite() || !std::isfinite(aisle_t) || !std::isfinite(turn_rad) ||
    (config.base.set_down_base_z_m && !std::isfinite(*config.base.set_down_base_z_m)))
  {
    return std::nullopt;
  }
  const Eigen::Isometry3d centre0 = world_from_grasp_tool0 * tool0_from_grasp_center;
  const Eigen::Vector3d approach = centre0.linear().col(2);
  if (std::abs(approach.z()) > 1.0e-3) {
    return std::nullopt;
  }
  const Eigen::Vector2d approach_xy = Eigen::Vector2d(approach.x(), approach.y()).normalized();
  const Eigen::Vector2d toward_robot = -approach_xy;
  const Eigen::Vector2d lateral(-toward_robot.y(), toward_robot.x());
  const Eigen::Isometry3d center_from_tool0 = tool0_from_grasp_center.inverse();
  const Eigen::Vector3d up = Eigen::Vector3d::UnitZ();

  const Eigen::Vector2d p0 = centre0.translation().head<2>();
  const double t0 = p0.dot(toward_robot);
  const double t1 = std::max(aisle_t, t0 + config.minimum_retract_m);
  const Eigen::Vector2d p1 = p0 + toward_robot * (t1 - t0);
  const Eigen::Vector2d p2 = p1 + lateral * (spot_xy.dot(lateral) - p0.dot(lateral));
  const Eigen::Vector2d p3 = p2 - toward_robot * (t1 - spot_xy.dot(toward_robot));

  const auto at = [&](const Eigen::Vector2d & xy, double z, const Eigen::Matrix3d & linear) {
      Eigen::Isometry3d centre = Eigen::Isometry3d::Identity();
      centre.linear() = linear;
      centre.translation() = Eigen::Vector3d(xy.x(), xy.y(), z);
      return Eigen::Isometry3d(centre * center_from_tool0);
    };
  const double z0 = centre0.translation().z();
  const double z_up = z0 + config.lift_m;
  const Eigen::Matrix3d r0 = centre0.linear();
  const Eigen::Matrix3d r_turned = Eigen::AngleAxisd(turn_rad, up).toRotationMatrix() * r0;

  StagingPoses poses;
  poses.grasp = world_from_grasp_tool0;
  poses.lift = at(p0, z_up, r0);
  poses.retract = at(p1, z_up, r0);
  poses.slide = at(p2, z_up, r0);
  poses.advance = at(p3, z_up, r0);
  poses.turned = at(p3, z_up, r_turned);
  const double z_down =
    config.base.set_down_base_z_m.value_or(z0) + config.base.set_down_clearance_m;
  poses.descended = at(p3, z_down, r_turned);
  poses.retreat = at(p3 - config.retreat_m * rotate_planar(approach_xy, turn_rad), z_down, r_turned);
  poses.return_descended = at(p0, z_down, r0);
  poses.carry_xy = {p0, p1, p2, p3};
  poses.original_xy = p0;
  poses.spot_xy = p3;
  poses.approach_xy = approach_xy;
  poses.turned_approach_xy = rotate_planar(approach_xy, turn_rad);
  const bool all_finite = finite_pose(poses.lift) && finite_pose(poses.retract) &&
    finite_pose(poses.slide) && finite_pose(poses.advance) && finite_pose(poses.turned) &&
    finite_pose(poses.descended) && finite_pose(poses.retreat) &&
    finite_pose(poses.return_descended);
  if (!all_finite) {
    return std::nullopt;
  }
  return poses;
}

std::optional<Eigen::Isometry3d> staging_turn_pose(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, const StagingPoses & poses, double turn_rad,
  double fraction)
{
  if (!finite_pose(world_from_grasp_tool0) || !finite_pose(tool0_from_grasp_center) ||
    !std::isfinite(turn_rad) || !std::isfinite(fraction))
  {
    return std::nullopt;
  }
  const Eigen::Isometry3d centre0 = world_from_grasp_tool0 * tool0_from_grasp_center;
  const Eigen::Isometry3d advance_centre = poses.advance * tool0_from_grasp_center;
  Eigen::Isometry3d centre = advance_centre;
  centre.linear() = Eigen::AngleAxisd(turn_rad * fraction, Eigen::Vector3d::UnitZ())
    .toRotationMatrix() * centre0.linear();
  return Eigen::Isometry3d(centre * tool0_from_grasp_center.inverse());
}

SpotCheck check_hand_clearance(
  const Eigen::Vector2d & centre, const Eigen::Vector2d & approach_xy,
  const std::vector<TrayFootprint> & others, const StagingConfig & config)
{
  SpotCheck check;
  if (!centre.allFinite() || !approach_xy.allFinite() || approach_xy.norm() < 1e-9) {
    check.verdict = SpotVerdict::kInvalid;
    check.detail = "hand position or approach direction not usable";
    return check;
  }
  const Eigen::Vector2d a = approach_xy.normalized();
  const Eigen::Vector2d lateral(-a.y(), a.x());
  const Eigen::Vector2d body_near = centre - config.hand_body_near_m * a;
  const Eigen::Vector2d body_far = centre - config.hand_body_far_m * a;
  double worst = std::numeric_limits<double>::infinity();
  std::string worst_id;
  bool occupied = false;
  for (const auto & other : others) {
    const Eigen::Vector2d d = other.center - centre;
    const double s = d.dot(a);
    const double l = std::abs(d.dot(lateral));
    const double ds = std::max(
      {-config.base.finger_half_length_m - s, 0.0, s - config.base.finger_half_length_m});
    const double dl = std::max(
      {config.base.finger_inner_half_m - l, 0.0, l - config.base.finger_outer_half_m});
    const double finger_gap = std::hypot(ds, dl) - other.radius_m;
    const double body_gap =
      distance_to_segment(other.center, body_far, body_near) - config.hand_body_radius_m -
      other.radius_m;
    if (finger_gap < config.base.finger_clearance_m || body_gap < config.hand_clearance_m) {
      occupied = true;
    }
    const double gap = std::min(finger_gap, body_gap);
    if (gap < worst) {
      worst = gap;
      worst_id = other.id;
    }
  }
  check.margin_m = worst;
  if (occupied) {
    check.verdict = SpotVerdict::kOccupied;
    std::ostringstream out;
    out << "the open hand would be " << worst << " m from tray product " << worst_id;
    check.detail = out.str();
    return check;
  }
  check.verdict = SpotVerdict::kFree;
  return check;
}

std::vector<TrayFootprint> staging_obstacles(const std::vector<StagingNeighbour> & entries)
{
  std::vector<TrayFootprint> kept;
  for (const auto & entry : entries) {
    if (entry.removed || entry.carried_away || entry.reserved_by_other_task ||
      entry.outside_stock_region)
    {
      continue;
    }
    kept.push_back(TrayFootprint{entry.id, entry.center, entry.radius_m});
  }
  return kept;
}

std::vector<StagingNeighbour> untracked_declared_neighbours(
  const std::vector<DeclaredProductFootprint> & declared, const std::set<std::string> & tracked_ids)
{
  std::vector<StagingNeighbour> entries;
  for (const auto & product : declared) {
    if (tracked_ids.count(product.id) != 0U) {continue;}  // world state carries it: its tracked pose is the evidence
    StagingNeighbour entry;
    entry.id = product.id;
    entry.center = product.center;
    entry.radius_m = product.radius_m;
    entry.outside_stock_region = !product.inside_stock_region;
    entries.push_back(std::move(entry));
  }
  return entries;
}

SpotCheck check_feed_lanes(
  const Eigen::Vector2d & spot_xy, double radius_m, const Eigen::Vector2d & toward_robot_xy,
  const std::vector<TrayFootprint> & others, const StagingConfig & config, const double own_lane_tolerance_m)
{
  SpotCheck check;
  if (!spot_xy.allFinite() || !toward_robot_xy.allFinite() || toward_robot_xy.norm() < 1e-9) {
    check.verdict = SpotVerdict::kInvalid;
    check.detail = "spot or feed direction not usable";
    return check;
  }
  const Eigen::Vector2d t = toward_robot_xy.normalized();
  const Eigen::Vector2d lateral(-t.y(), t.x());
  double worst = std::numeric_limits<double>::infinity();
  std::string worst_id;
  for (const auto & other : others) {
    const Eigen::Vector2d d = spot_xy - other.center;
    if (d.dot(t) <= 0.0) {
      continue;  // level with or behind this product: it is not ahead of it
    }
    if (std::abs(d.dot(lateral)) <= own_lane_tolerance_m) {
      continue;  // a column mate of the slot itself
    }
    const double half = other.radius_m + radius_m + config.feed_lane_margin_m;
    const double gap = std::abs(d.dot(lateral)) - half;
    if (gap < worst) {
      worst = gap;
      worst_id = other.id;
    }
  }
  check.margin_m = worst;
  if (worst < 0.0) {
    check.verdict = SpotVerdict::kOccupied;
    std::ostringstream out;
    out << "the spot stands ahead of tray product " << worst_id << " inside its feed lane";
    check.detail = out.str();
    return check;
  }
  check.verdict = SpotVerdict::kFree;
  return check;
}

SpotCheck check_closed_hand(
  const Eigen::Vector2d & centre, const Eigen::Vector2d & approach_xy,
  const std::vector<TrayFootprint> & others, const ClosedHandConfig & config)
{
  SpotCheck check;
  if (!centre.allFinite() || !approach_xy.allFinite() || approach_xy.norm() < 1e-9) {
    check.verdict = SpotVerdict::kInvalid;
    check.detail = "grasp centre or approach direction not usable";
    return check;
  }
  const Eigen::Vector2d a = approach_xy.normalized();
  const Eigen::Vector2d lateral(-a.y(), a.x());
  double worst = std::numeric_limits<double>::infinity();
  std::string worst_id;
  for (const auto & other : others) {
    const Eigen::Vector2d d = other.center - centre;
    const double s = d.dot(a);
    const double l = std::abs(d.dot(lateral));
    const double ds = std::max({-config.half_length_m - s, 0.0, s - config.half_length_m});
    const double dl = std::max({config.inner_half_m - l, 0.0, l - (config.inner_half_m + config.thickness_m)});
    const double gap = std::hypot(ds, dl) - other.radius_m;
    if (gap < worst) {
      worst = gap;
      worst_id = other.id;
    }
  }
  check.margin_m = worst;
  if (worst < config.margin_m) {
    check.verdict = SpotVerdict::kOccupied;
    std::ostringstream out;
    out << "the closed hand would be " << worst << " m from tray product " << worst_id
        << " (needs " << config.margin_m << " m)";
    check.detail = out.str();
    return check;
  }
  check.verdict = SpotVerdict::kFree;
  return check;
}

SpotCheck check_transfer_closed_hand(
  const Eigen::Vector2d & product_xy, const Eigen::Vector2d & approach_xy, double product_radius_m,
  const std::vector<TrayFootprint> & others)
{
  ClosedHandConfig config;
  config.inner_half_m = product_radius_m + 0.0025;  // the real hold clearance of the weld hold
  config.margin_m = kTransferClosedHandMarginM;
  return check_closed_hand(product_xy, approach_xy, others, config);
}

SpotCheck check_hand_turn(
  const Eigen::Vector2d & centre, const Eigen::Vector2d & approach_xy, double turn_rad,
  const std::vector<TrayFootprint> & others, const StagingConfig & config)
{
  const double step = std::max(config.yaw_sample_deg, 0.5) * kDegToRad;
  const std::size_t count =
    static_cast<std::size_t>(std::ceil(std::abs(turn_rad) / step - 1.0e-9));
  SpotCheck worst;
  worst.verdict = SpotVerdict::kFree;
  worst.margin_m = std::numeric_limits<double>::infinity();
  for (std::size_t k = 0U; k <= count; ++k) {
    const double fraction = count == 0U ? 0.0 : static_cast<double>(k) / static_cast<double>(count);
    const auto here = check_hand_clearance(
      centre, rotate_planar(approach_xy, turn_rad * fraction), others, config);
    if (here.verdict == SpotVerdict::kInvalid) {
      return here;
    }
    if (here.verdict == SpotVerdict::kOccupied && worst.verdict == SpotVerdict::kFree) {
      worst = here;
      worst.detail = "turning there: " + here.detail;
      continue;
    }
    if (worst.verdict == SpotVerdict::kFree) {
      worst.margin_m = std::min(worst.margin_m, here.margin_m);
    } else if (here.verdict == SpotVerdict::kOccupied) {
      worst.margin_m = std::min(worst.margin_m, here.margin_m);
    }
  }
  return worst;
}

SpotCheck check_hand_retreat(
  const Eigen::Vector2d & centre, const Eigen::Vector2d & turned_approach_xy,
  const std::vector<TrayFootprint> & others, const StagingConfig & config)
{
  SpotCheck result;
  result.verdict = SpotVerdict::kFree;
  result.margin_m = std::numeric_limits<double>::infinity();
  if (!centre.allFinite() || !turned_approach_xy.allFinite() || turned_approach_xy.norm() < 1e-9) {
    result.verdict = SpotVerdict::kInvalid;
    result.detail = "retreat not usable";
    return result;
  }
  const Eigen::Vector2d a = turned_approach_xy.normalized();
  const std::size_t steps = std::max<std::size_t>(
    1U, static_cast<std::size_t>(std::ceil(config.retreat_m / config.sample_step_m)));
  for (std::size_t k = 0U; k <= steps; ++k) {
    const Eigen::Vector2d at = centre - a * (config.retreat_m * static_cast<double>(k) / steps);
    const auto hand = check_hand_clearance(at, a, others, config);
    result.margin_m = std::min(result.margin_m, hand.margin_m);
    if (hand.verdict != SpotVerdict::kFree) {
      result.verdict = SpotVerdict::kOccupied;
      result.detail = "the retreat: " + hand.detail;
      return result;
    }
  }
  return result;
}

SpotCheck check_carry(
  const std::vector<Eigen::Vector2d> & carry_xy, const Eigen::Vector2d & approach_xy,
  double radius_m, const std::vector<TrayFootprint> & others, const StagingConfig & config)
{
  SpotCheck result;
  result.verdict = SpotVerdict::kFree;
  result.margin_m = std::numeric_limits<double>::infinity();
  if (carry_xy.size() < 2U || !std::isfinite(radius_m)) {
    result.verdict = SpotVerdict::kInvalid;
    result.detail = "no carry to check";
    return result;
  }
  double travelled = 0.0;
  for (std::size_t leg = 0U; leg + 1U < carry_xy.size(); ++leg) {
    const Eigen::Vector2d from = carry_xy[leg];
    const Eigen::Vector2d to = carry_xy[leg + 1U];
    const double length = (to - from).norm();
    const std::size_t steps =
      std::max<std::size_t>(1U, static_cast<std::size_t>(std::ceil(length / config.sample_step_m)));
    for (std::size_t k = 0U; k <= steps; ++k) {
      const double along = length * static_cast<double>(k) / static_cast<double>(steps);
      if (travelled + along < config.carry_skip_m) {
        continue;
      }
      const Eigen::Vector2d at = from + (to - from) * (static_cast<double>(k) / steps);
      const auto hand = check_hand_clearance(at, approach_xy, others, config);
      double product_gap = std::numeric_limits<double>::infinity();
      std::string product_id;
      for (const auto & other : others) {
        const double gap = (at - other.center).norm() - radius_m - other.radius_m;
        if (gap < product_gap) {
          product_gap = gap;
          product_id = other.id;
        }
      }
      const double margin = std::min(hand.margin_m, product_gap);
      result.margin_m = std::min(result.margin_m, margin);
      if (hand.verdict != SpotVerdict::kFree || product_gap < config.carry_gap_m) {
        result.verdict = SpotVerdict::kOccupied;
        std::ostringstream out;
        out << "the carry leg " << leg + 1U << " passes " << margin << " m from a tray product ("
            << (hand.verdict != SpotVerdict::kFree ? hand.detail : "the held product vs " + product_id)
            << ")";
        result.detail = out.str();
        return result;
      }
    }
    travelled += length;
  }
  return result;
}

std::optional<StagingChoice> evaluate_staging_spot(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, const Eigen::Vector2d & spot_xy, double turn_rad,
  double radius_m, const std::vector<TrayFootprint> & others, const Eigen::AlignedBox2d & tray_bounds,
  const StagingConfig & config, double product_gap_m)
{
  if (!finite_pose(world_from_grasp_tool0) || !finite_pose(tool0_from_grasp_center) || !spot_xy.allFinite() ||
    tray_bounds.isEmpty() || validate_staging_request(turn_rad / kDegToRad, config))
  {
    return std::nullopt;
  }
  const Eigen::Isometry3d centre0 = world_from_grasp_tool0 * tool0_from_grasp_center;
  const Eigen::Vector3d approach = centre0.linear().col(2);
  if (std::abs(approach.z()) > 1.0e-3) {
    return std::nullopt;
  }
  const Eigen::Vector2d approach_xy = Eigen::Vector2d(approach.x(), approach.y()).normalized();
  const Eigen::Vector2d toward_robot = -approach_xy;
  const Eigen::Vector2d original = centre0.translation().head<2>();
  double aisle_t = original.dot(toward_robot) + config.minimum_retract_m;
  for (const auto & other : others) {
    aisle_t = std::max(
      aisle_t, other.center.dot(toward_robot) + other.radius_m +
      std::max(config.base.finger_half_length_m, radius_m + config.carry_gap_m) + config.aisle_clearance_m);
  }
  auto base = config.base;
  base.product_gap_m = product_gap_m;
  const auto footprint = check_target_spot(spot_xy, radius_m, others, tray_bounds, base);
  if (footprint.verdict != SpotVerdict::kFree) {
    return std::nullopt;
  }
  // The slot is ahead of its own column mates by definition: those are exempt (0.02 m of axis offset).
  if (check_feed_lanes(spot_xy, radius_m, toward_robot, others, config, 0.02).verdict != SpotVerdict::kFree) {
    return std::nullopt;
  }
  const auto turn = check_hand_turn(spot_xy, approach_xy, turn_rad, others, config);
  if (turn.verdict != SpotVerdict::kFree) {
    return std::nullopt;
  }
  const auto poses = build_staging_poses(
    world_from_grasp_tool0, tool0_from_grasp_center, spot_xy, aisle_t, turn_rad, config);
  if (!poses) {
    return std::nullopt;
  }
  if (check_hand_retreat(spot_xy, poses->turned_approach_xy, others, config).verdict != SpotVerdict::kFree) {
    return std::nullopt;
  }
  // The last carry_skip_m of the descent into a slot mirrors the retract the grasp itself made out of it (the first
  // carry_skip_m of a carry is not checked either): the column mates stand within millimetres of it by definition.
  auto path = poses->carry_xy;
  if (path.size() >= 2U) {
    const Eigen::Vector2d last_leg = path[path.size() - 1U] - path[path.size() - 2U];
    const double length = last_leg.norm();
    if (length > config.carry_skip_m) {
      path.back() = path[path.size() - 2U] + last_leg * ((length - config.carry_skip_m) / length);
    } else {
      path.pop_back();
    }
  }
  const auto carry = check_carry(path, approach_xy, radius_m, others, config);
  if (carry.verdict != SpotVerdict::kFree) {
    return std::nullopt;
  }
  return StagingChoice{
    spot_xy, aisle_t, std::min({footprint.margin_m, turn.margin_m, carry.margin_m}), *poses};
}

StagingSearch choose_staging_spot(
  const Eigen::Isometry3d & world_from_grasp_tool0,
  const Eigen::Isometry3d & tool0_from_grasp_center, double turn_rad, double radius_m,
  const std::vector<TrayFootprint> & others, const Eigen::AlignedBox2d & tray_bounds,
  const StagingConfig & config)
{
  StagingSearch search;
  if (const auto bad = validate_staging_request(turn_rad / kDegToRad, config)) {
    search.refusal_detail = *bad;
    return search;
  }
  if (!finite_pose(world_from_grasp_tool0) || !finite_pose(tool0_from_grasp_center) ||
    tray_bounds.isEmpty())
  {
    search.refusal_detail = "grasp or tray bounds not usable";
    return search;
  }
  const Eigen::Isometry3d centre0 = world_from_grasp_tool0 * tool0_from_grasp_center;
  const Eigen::Vector3d approach = centre0.linear().col(2);
  if (std::abs(approach.z()) > 1.0e-3) {
    search.refusal_detail = "the grasp is not a horizontal side grasp";
    return search;
  }
  const Eigen::Vector2d approach_xy = Eigen::Vector2d(approach.x(), approach.y()).normalized();
  const Eigen::Vector2d toward_robot = -approach_xy;
  const Eigen::Vector2d original = centre0.translation().head<2>();
  // The aisle: the slide runs where the fingers' leading tips keep their clearance from the front-most product.
  double aisle_t = original.dot(toward_robot) + config.minimum_retract_m;
  for (const auto & other : others) {
    aisle_t = std::max(
      aisle_t, other.center.dot(toward_robot) + other.radius_m +
      std::max(config.base.finger_half_length_m, radius_m + config.carry_gap_m) +
      config.aisle_clearance_m);
  }
  constexpr double kMarginCap = 0.15;
  struct Ranked
  {
    double margin;
    double length;
    StagingChoice choice;
  };
  std::vector<Ranked> all;
  double best_margin = -1.0;
  double best_length = std::numeric_limits<double>::infinity();
  const double step = std::max(config.search_step_m, 0.005);
  for (double x = tray_bounds.min().x(); x <= tray_bounds.max().x() + 1e-9; x += step) {
    for (double y = tray_bounds.min().y(); y <= tray_bounds.max().y() + 1e-9; y += step) {
      const Eigen::Vector2d spot(x, y);
      if ((spot - original).norm() < config.minimum_spot_distance_m) {
        continue;
      }
      ++search.examined;
      const auto footprint = check_target_spot(spot, radius_m, others, tray_bounds, config.base);
      if (footprint.verdict != SpotVerdict::kFree) {
        ++search.refused_spot;
        continue;
      }
      if (check_feed_lanes(spot, radius_m, toward_robot, others, config).verdict != SpotVerdict::kFree) {
        ++search.refused_feed;
        continue;
      }
      const auto turn = check_hand_turn(spot, approach_xy, turn_rad, others, config);
      if (turn.verdict != SpotVerdict::kFree) {
        ++search.refused_turn;
        continue;
      }
      const auto poses = build_staging_poses(
        world_from_grasp_tool0, tool0_from_grasp_center, spot, aisle_t, turn_rad, config);
      if (!poses) {
        ++search.refused_carry;
        continue;
      }
      if (check_hand_retreat(spot, poses->turned_approach_xy, others, config).verdict !=
        SpotVerdict::kFree)
      {
        ++search.refused_turn;
        continue;
      }
      const auto carry = check_carry(poses->carry_xy, approach_xy, radius_m, others, config);
      if (carry.verdict != SpotVerdict::kFree) {
        ++search.refused_carry;
        continue;
      }
      // The carry runs at the aisle's own clearance by construction, so it does not rank spots.
      const double margin = std::min({footprint.margin_m, turn.margin_m, kMarginCap});
      double length = 0.0;
      for (std::size_t i = 0U; i + 1U < poses->carry_xy.size(); ++i) {
        length += (poses->carry_xy[i + 1U] - poses->carry_xy[i]).norm();
      }
      if (margin > best_margin + 1e-9 || (std::abs(margin - best_margin) <= 1e-9 && length < best_length)) {
        best_margin = margin;
        best_length = length;
        search.choice = StagingChoice{
          spot, aisle_t, std::min({footprint.margin_m, turn.margin_m, carry.margin_m}), *poses};
      }
      all.push_back(Ranked{
        margin, length,
        StagingChoice{spot, aisle_t, std::min({footprint.margin_m, turn.margin_m, carry.margin_m}), *poses}});
    }
  }
  // Rank by the same key as the choice (capped margin, then the shorter carry) and keep distinct spots.
  std::stable_sort(all.begin(), all.end(), [](const Ranked & a, const Ranked & b) {
      if (std::abs(a.margin - b.margin) > 1e-9) {return a.margin > b.margin;}
      return a.length < b.length;
    });
  for (const auto & candidate : all) {
    if (search.ranked.size() >= std::max<std::size_t>(config.candidate_count, 1U)) {break;}
    bool distinct = true;
    for (const auto & kept : search.ranked) {
      if ((kept.spot_xy - candidate.choice.spot_xy).norm() < config.candidate_separation_m) {distinct = false;}
    }
    if (distinct) {search.ranked.push_back(candidate.choice);}
  }
  if (!search.choice) {
    std::ostringstream out;
    out << "no staging spot: " << search.examined << " tray spots examined, " << search.refused_spot
        << " refused for the product's footprint, " << search.refused_feed << " for a feed lane, "
        << search.refused_turn
        << " for the turned hand, " << search.refused_carry << " for the carry";
    search.refusal_detail = out.str();
  }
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
