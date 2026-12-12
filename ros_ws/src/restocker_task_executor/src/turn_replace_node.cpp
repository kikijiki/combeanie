// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

// CMB-124 step 1: the turn_replace_product action server.
//
// A tray product is picked with the executor's own grasp and hold (the generated side-grasp
// candidate, the world-state reservation, the planning-scene lease and the attach transaction),
// lifted, carried a short way toward the robot, turned about its vertical axis in straight legs,
// set down, released and left for the ordinary observation path to re-track. The order of the legs
// and the failure ladder are owned by TurnReplaceMachine; this file only carries them out through
// the same ports the coordinator uses. It is not wired into the campaign or the learned duty.
//
// Every leg after the grasp is a straight line (the motion port checks a linear path against the
// scene with the product attached and bounds the held product's tilt), so the held axis stays
// vertical by construction. The turn is split into legs of at most 15 degrees so that the chord
// of the tool's arc keeps the product within about a millimetre of its spot.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <restocker_interfaces/action/turn_replace_product.hpp>
#include <restocker_world_state/ros_conversions.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "restocker_task_executor/grasp_candidates.hpp"
#include "restocker_task_executor/gripper_geometry.hpp"
#include "restocker_task_executor/gripper_port.hpp"
#include "restocker_task_executor/manipulation_geometry.hpp"
#include "restocker_task_executor/moveit_motion_port.hpp"
#include "restocker_task_executor/ros_attachment_port.hpp"
#include "restocker_task_executor/ros_gripper_port.hpp"
#include "restocker_task_executor/scene_geometry.hpp"
#include "restocker_task_executor/task_selection.hpp"
#include "restocker_task_executor/transfer_path_constraints.hpp"
#include "restocker_task_executor/turn_replace_geometry.hpp"
#include "restocker_task_executor/turn_replace_machine.hpp"
#include "restocker_task_executor/world_state_async_port.hpp"
#include "restocker_task_executor/world_state_port_contract.hpp"

namespace restocker_task_executor
{
namespace
{

using Action = restocker_interfaces::action::TurnReplaceProduct;
using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
using restocker_world_state::GraspState;
using restocker_world_state::ObjectId;
using restocker_world_state::TrackedObject;
using restocker_world_state::WorldStateSnapshot;
using namespace std::chrono_literals;

constexpr double kTurnLegDeg = 15.0;
// CMB-126: an off-tray product can be re-measured between the pre-grasp proof and the approach
// (the station duty publishes its verdict twice and two proposals can disagree by ~22 mm). The
// approach therefore refreshes to the current pose when it moved by more than noise but no more
// than this bound; a larger move is refused rather than chased.
constexpr double kApproachPoseRefreshNoiseM = 0.002;
constexpr double kApproachPoseRefreshToleranceM = 0.05;
// CMB-126: a station place carries a tray product across the tray row to the pad; its base must
// clear the tallest catalogue product on the way, plus this much.
constexpr double kStationPlaceCarryClearanceM = 0.02;

[[nodiscard]] Action::Result::_outcome_type outcome_of(TurnReplaceResult result)
{
  switch (result) {
    case TurnReplaceResult::kTurnedAndReplaced: return Action::Result::OUTCOME_TURNED_AND_REPLACED;
    case TurnReplaceResult::kReplacedNotRetracked:
      return Action::Result::OUTCOME_REPLACED_NOT_RETRACKED;
    case TurnReplaceResult::kRefusedUnchanged: return Action::Result::OUTCOME_REFUSED_UNCHANGED;
    case TurnReplaceResult::kFailedUnchanged: return Action::Result::OUTCOME_FAILED_UNCHANGED;
    case TurnReplaceResult::kReturnedToOriginal:
      return Action::Result::OUTCOME_RETURNED_TO_ORIGINAL;
    case TurnReplaceResult::kDisplacedReleased: return Action::Result::OUTCOME_DISPLACED_RELEASED;
    case TurnReplaceResult::kHeldOperatorRequired:
      return Action::Result::OUTCOME_HELD_OPERATOR_REQUIRED;
    case TurnReplaceResult::kCanceled: return Action::Result::OUTCOME_CANCELED;
    case TurnReplaceResult::kDeclinedUnchanged: return Action::Result::OUTCOME_DECLINED_UNCHANGED;
    case TurnReplaceResult::kDiscarded: return Action::Result::OUTCOME_DISCARDED;
    case TurnReplaceResult::kNone: break;
  }
  return Action::Result::OUTCOME_UNSET;
}

[[nodiscard]] std::optional<TurnReplaceSurface> surface_of(std::uint8_t value)
{
  switch (value) {
    case Action::Goal::SURFACE_TRAY: return TurnReplaceSurface::kTray;
    case Action::Goal::SURFACE_INSPECTION_STATION: return TurnReplaceSurface::kInspectionStation;
    case Action::Goal::SURFACE_DISCARD: return TurnReplaceSurface::kDiscard;
  }
  return std::nullopt;
}

[[nodiscard]] const char * surface_id_for(TurnReplaceSurface surface)
{
  switch (surface) {
    case TurnReplaceSurface::kInspectionStation: return kInspectionStationSurfaceId;
    case TurnReplaceSurface::kDiscard: return kDiscardBoxSurfaceId;
    case TurnReplaceSurface::kTray: break;
  }
  return "";
}

[[nodiscard]] geometry_msgs::msg::Pose pose_msg(const Eigen::Isometry3d & pose)
{
  return tf2::toMsg(pose);
}

// What one command reported, in the machine's two words plus a reason.
struct StepVerdict
{
  TurnReplaceEvent event{TurnReplaceEvent::kFailed};
  std::string detail;
};

class TurnReplaceNode
{
public:
  explicit TurnReplaceNode(const rclcpp::NodeOptions & options)
  : node_(std::make_shared<rclcpp::Node>("turn_replace", options))
  {
    load_configuration();
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, true);
    completion_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    world_state_ = std::make_unique<WorldStateAsyncPort>(*node_, completion_group_, service_names_);

    rclcpp::NodeOptions motion_options;
    motion_options.automatically_declare_parameters_from_overrides(true);
    motion_options.parameter_overrides(node_->get_node_options().parameter_overrides());
    MoveItMotionPortConfig motion_config;
    motion_config.planning_frame = planning_frame_;
    motion_config.require_planning_scene_authority = require_scene_authority_;
    motion_ = std::make_unique<MoveItMotionPort>(
      motion_options, motion_config, "turn_replace_motion_client");
    rclcpp::NodeOptions manipulation_options;
    manipulation_options.automatically_declare_parameters_from_overrides(true);
    gripper_ = std::make_unique<RosGripperPort>(
      manipulation_options, RosGripperPortConfig{}, "turn_replace_gripper_client");
    RosAttachmentPortConfig attachment_config;
    attachment_config.operation_id_prefix = "turn-replace";
    attachment_ = std::make_unique<RosAttachmentPort>(
      manipulation_options, attachment_config, "turn_replace_attachment_client");

    server_ = rclcpp_action::create_server<Action>(
      node_, "turn_replace_product",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
        return handle_goal(*goal);
      },
      [this](const std::shared_ptr<GoalHandle> &) {
        cancel_requested_.store(true);
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {
        // The previous cycle has finished (a goal is refused while busy_ holds): reap its thread.
        if (worker_.joinable()) {
          worker_.join();
        }
        worker_ = std::thread([this, handle]() {run_cycle(handle);});
      });
    RCLCPP_INFO(node_->get_logger(), "turn_replace_product server ready");
  }

  ~TurnReplaceNode()
  {
    cancel_requested_.store(true);
    if (worker_.joinable()) {
      worker_.join();
    }
    if (motion_) {motion_->shutdown();}
    if (gripper_) {gripper_->shutdown();}
    if (attachment_) {attachment_->shutdown();}
  }

  TurnReplaceNode(const TurnReplaceNode &) = delete;
  TurnReplaceNode & operator=(const TurnReplaceNode &) = delete;

  [[nodiscard]] rclcpp::Node::SharedPtr node() const {return node_;}

private:
  template<typename Value>
  [[nodiscard]] Value declare(const std::string & name, const Value & fallback)
  {
    return node_->has_parameter(name) ? node_->get_parameter(name).get_value<Value>() :
           node_->declare_parameter<Value>(name, fallback);
  }

  void load_configuration()
  {
    planning_frame_ = declare("planning_frame", std::string("world"));
    workcell_root_frame_ = declare("workcell_root_frame", std::string("shelf"));
    require_scene_authority_ = declare("require_planning_scene_authority", true);
    const auto catalog_path = declare("product_catalog_path", std::string());
    const auto geometry_path = declare("workcell_geometry_path", std::string());
    const auto gripper_path = declare("gripper_geometry_path", std::string());
    if (catalog_path.empty() || geometry_path.empty() || gripper_path.empty()) {
      throw std::invalid_argument(
              "product_catalog_path, workcell_geometry_path and gripper_geometry_path must be set");
    }
    auto catalog = ProductCollisionCatalog::load(std::filesystem::path(catalog_path));
    if (!catalog) {
      throw std::invalid_argument("invalid product catalog: " + catalog.error().detail);
    }
    catalog_ = std::make_unique<ProductCollisionCatalog>(std::move(catalog.value()));
    // CMB-117B (replan): the scenario-declared products. The planning scene carries each as an obstacle until world state
    // tracks it, so the staging search must keep clear of it too (a box perception never admits is not in the snapshot).
    const auto scenario_path = declare("scenario_path", std::string());
    if (!scenario_path.empty()) {
      const auto declared = load_scenario_products(std::filesystem::path(scenario_path));
      if (!declared) {
        throw std::invalid_argument("invalid scenario products: " + declared.error().detail);
      }
      for (const auto & product : declared.value()) {
        const auto entry = catalog_->entries().find(product.geometry_key);
        if (entry == catalog_->entries().end()) {
          throw std::invalid_argument("scenario product " + product.source_object_id + " names an unknown geometry_key");
        }
        const auto & primitive = entry->second.primitive;
        const auto & dims = primitive.dimensions;
        const double radius =
          (primitive.type == shape_msgs::msg::SolidPrimitive::BOX && dims.size() >= 2U) ?
          0.5 * std::hypot(dims[0], dims[1]) : (dims.size() >= 2U ? dims[1] : 0.06);
        declared_products_.push_back(
          DeclaredProduct{product.source_object_id, product.planning_from_product.translation(), radius});
      }
    }
    auto geometry = load_manipulation_geometry(std::filesystem::path(geometry_path));
    if (!geometry) {
      throw std::invalid_argument("invalid workcell geometry: " + geometry.error().detail);
    }
    workcell_ = std::move(geometry.value());
    auto gripper = load_gripper_staging_geometry(std::filesystem::path(gripper_path));
    if (!gripper) {
      throw std::invalid_argument("invalid gripper geometry: " + gripper.error().detail);
    }
    gripper_geometry_ = std::move(gripper.value());

    // The same parameters, with the same defaults, as the coordinator's grasp and selection
    // configuration, so a grasp generated here is the grasp the coordinator would generate.
    constexpr double kHalfPi = 1.5707963267948966;
    selection_.maximum_object_age =
      std::chrono::milliseconds(declare("selection.maximum_object_age_ms", 500));
    selection_.lane_evidence_validity =
      std::chrono::milliseconds(declare("selection.lane_evidence_validity_ms", 60000));
    selection_.maximum_robot_age =
      std::chrono::milliseconds(declare("selection.maximum_robot_age_ms", 500));
    selection_.maximum_future_skew =
      std::chrono::milliseconds(declare("selection.maximum_future_skew_ms", 50));
    selection_.stock_containment_margin_m = declare("selection.stock_containment_margin_m", 0.0);
    selection_.stock_boundary_tolerance_m = declare("selection.stock_boundary_tolerance_m", 0.002);
    selection_.maximum_upright_tilt_rad = declare("selection.maximum_upright_tilt_rad", 0.05);
    selection_.destination_entry_depth_tolerance_m =
      declare("selection.destination_entry_depth_tolerance_m", 0.010);
    grasp_.approach_yaws_rad = declare(
      "grasp.approach_yaws_rad", std::vector<double>{kHalfPi, -kHalfPi, 0.0});
    grasp_.minimum_center_height_above_base_m =
      declare("grasp.minimum_center_height_above_base_m", 0.111);
    grasp_.maximum_top_above_center_m = declare("grasp.maximum_top_above_center_m", 0.080);
    grasp_.pregrasp_distance_m = declare("grasp.pregrasp_distance_m", 0.18);
    grasp_.retract_distance_m = declare("grasp.retract_distance_m", 0.12);
    grasp_.retract_lift_m = declare("grasp.retract_lift_m", 0.010);
    grasp_.open_clearance_per_side_m = gripper_geometry_.open_clearance_per_side_m;
    grasp_.hold_clearance_per_side_m = gripper_geometry_.hold_clearance_per_side_m;
    grasp_.physical_hold = gripper_geometry_.physical_hold;
    grasp_.hold_interference_per_side_m = gripper_geometry_.hold_interference_per_side_m;
    grasp_.maximum_open_joint_position_m = gripper_geometry_.maximum_open_target_m;
    grasp_.rail_travel_weight = declare("grasp.score.rail_travel_weight", 1.0);
    grasp_.rear_access_weight = declare("grasp.score.rear_access_weight", 1.0);
    grasp_.wrist_clearance_weight = declare("grasp.score.wrist_clearance_weight", 1.0);
    grasp_.maximum_upright_tilt_rad = selection_.maximum_upright_tilt_rad;
    pregrasp_margin_m_ = declare("motion.pregrasp_continuation_vertical_margin_m", 0.005);
    planning_time_ = std::chrono::milliseconds(declare("task.planning_timeout_ms", 20000));
    segment_wait_ = std::chrono::milliseconds(declare("task.segment_wait_ms", 240000));
    retrack_timeout_ = std::chrono::milliseconds(declare("retrack_timeout_ms", 5000));
    neighbour_max_age_s_ = declare("neighbour_max_age_s", 90.0);
    retrack_tolerance_m_ = declare("retrack_tolerance_m", 0.015);
    // CMB-126: an unnamed station source has no catalogued cylinder to size its grasp from; the
    // caller that knows the scene supplies one. Zero (the default) leaves such a source
    // unselectable, exactly as before.
    station_unknown_source_radius_m_ = declare("station.unknown_source_radius_m", 0.0);
    station_unknown_source_height_m_ = declare("station.unknown_source_height_m", 0.0);
    geometry_.lift_m = declare("turn.lift_m", geometry_.lift_m);
    geometry_.forward_m = declare("turn.forward_m", geometry_.forward_m);
    geometry_.edge_margin_m = declare("turn.edge_margin_m", geometry_.edge_margin_m);
    geometry_.product_gap_m = declare("turn.product_gap_m", geometry_.product_gap_m);
    staging_.base = geometry_;
    staging_.maximum_turn_deg = declare("staging.maximum_turn_deg", 60.0);
    closed_hand_margin_m_ = declare("closed_hand_margin_m", kClosedHandMarginM);
    grasp_escape_links_ = declare(
      "grasp_escape_finger_links", std::vector<std::string>{"left_finger", "right_finger"});
  }

  [[nodiscard]] rclcpp_action::GoalResponse handle_goal(const Action::Goal & goal)
  {
    if (goal.source_object_id.empty() && goal.object_id == 0U) {
      RCLCPP_WARN(node_->get_logger(), "rejecting a goal that names no product");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal.anchor_lane_id.empty()) {
      RCLCPP_WARN(node_->get_logger(), "rejecting a goal without an anchor lane");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!surface_of(goal.target_surface)) {
      RCLCPP_WARN(
        node_->get_logger(), "rejecting a goal with unknown target_surface %u",
        static_cast<unsigned>(goal.target_surface));
      return rclcpp_action::GoalResponse::REJECT;
    }
    bool expected = false;
    if (!busy_.compare_exchange_strong(expected, true)) {
      RCLCPP_WARN(node_->get_logger(), "rejecting a goal while another is outstanding");
      return rclcpp_action::GoalResponse::REJECT;
    }
    cancel_requested_.store(false);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // ---- blocking wrappers over the asynchronous ports ----------------------------------------

  [[nodiscard]] OperationCorrelation next_correlation()
  {
    std::lock_guard lock(correlation_mutex_);
    return OperationCorrelation{goal_generation_, ++operation_generation_};
  }

  [[nodiscard]] std::optional<WorldStateSnapshot> read_snapshot(std::string & detail)
  {
    auto request = std::make_shared<WorldStateAsyncPort::GetSnapshot::Request>();
    request->include_removed = false;
    request->include_events = false;
    auto promise = std::make_shared<std::promise<
        AsyncServiceCompletion<WorldStateAsyncPort::GetSnapshot::Response>>>();
    auto future = promise->get_future();
    const auto sent = world_state_->get_snapshot(
      next_correlation(), request,
      [promise](AsyncServiceCompletion<WorldStateAsyncPort::GetSnapshot::Response> completion) {
        promise->set_value(std::move(completion));
      });
    if (!sent) {
      detail = "snapshot request refused: " + sent.detail;
      return std::nullopt;
    }
    if (future.wait_for(3s) != std::future_status::ready) {
      (void)world_state_->remove_pending_request(*sent.handle);
      detail = "snapshot request timed out";
      return std::nullopt;
    }
    const auto completion = future.get();
    if (!completion.has_response()) {
      detail = "snapshot transport failed: " + completion.transport_error;
      return std::nullopt;
    }
    auto converted = restocker_world_state::snapshot_from_message(
      completion.response->snapshot, planning_frame_);
    if (!converted) {
      detail = "snapshot is invalid: " + converted.error().detail;
      return std::nullopt;
    }
    return std::move(converted.value());
  }

  [[nodiscard]] MotionCompletion run_motion(MotionGoal goal)
  {
    auto promise = std::make_shared<std::promise<MotionCompletion>>();
    auto future = promise->get_future();
    const auto sent = motion_->submit(
      next_correlation(), std::move(goal),
      [promise](MotionCompletion completion) {promise->set_value(std::move(completion));});
    if (!sent) {
      MotionCompletion refused;
      refused.outcome = MotionOutcome::kUnavailable;
      refused.detail = "motion submission refused: " + sent.detail;
      return refused;
    }
    if (future.wait_for(segment_wait_) != std::future_status::ready) {
      motion_->cancel();
      future.wait_for(30s);
      MotionCompletion timed_out;
      timed_out.outcome = MotionOutcome::kTimedOut;
      timed_out.detail = "motion did not complete inside the node's wait";
      return timed_out;
    }
    return future.get();
  }

  [[nodiscard]] GripperCompletion run_gripper(GripperGoal goal)
  {
    auto promise = std::make_shared<std::promise<GripperCompletion>>();
    auto future = promise->get_future();
    const auto sent = gripper_->submit(
      next_correlation(), std::move(goal),
      [promise](GripperCompletion completion) {promise->set_value(std::move(completion));});
    if (!sent) {
      GripperCompletion refused;
      refused.outcome = GripperOutcome::kUnavailable;
      refused.detail = "gripper submission refused: " + sent.detail;
      return refused;
    }
    if (future.wait_for(60s) != std::future_status::ready) {
      gripper_->cancel();
      future.wait_for(15s);
      GripperCompletion timed_out;
      timed_out.outcome = GripperOutcome::kTimedOut;
      timed_out.detail = "gripper did not complete inside the node's wait";
      return timed_out;
    }
    return future.get();
  }

  [[nodiscard]] AttachmentCompletion run_attachment(AttachmentGoal goal)
  {
    auto promise = std::make_shared<std::promise<AttachmentCompletion>>();
    auto future = promise->get_future();
    const auto sent = attachment_->submit(
      next_correlation(), std::move(goal),
      [promise](AttachmentCompletion completion) {promise->set_value(std::move(completion));});
    if (!sent) {
      AttachmentCompletion refused;
      refused.outcome = AttachmentOutcome::kUnavailable;
      refused.detail = "attachment submission refused: " + sent.detail;
      return refused;
    }
    // The saga must run to a terminal state; only the port's own deadlines end it.
    return future.get();
  }

  // ---- one cycle ---------------------------------------------------------------------------

  struct Cycle
  {
    Action::Goal goal;
    std::optional<WorldStateSnapshot> snapshot;
    std::optional<SelectedTaskPair> selection;
    std::optional<GraspCandidate> grasp;
    std::optional<TurnReplacePoses> poses;
    std::optional<TaskReservationCapability> reservation;
    Eigen::Isometry3d world_from_shelf{Eigen::Isometry3d::Identity()};
    Eigen::AlignedBox2d tray_bounds;
    // The product pose the grasp and the pre-grasp proof were generated from. The approach
    // refreshes to the world state's current pose if it moved before the arm entered the grasp.
    Eigen::Isometry3d object_pose_at_grasp{Eigen::Isometry3d::Identity()};
    // CMB-126: the passive surface this cycle sets down on, and its placement footprint in the
    // planning frame (the tray bounds, the pad face or the box cavity).
    TurnReplaceSurface surface{TurnReplaceSurface::kTray};
    Eigen::AlignedBox2d surface_bounds;
    double turn_rad{0.0};
    double forward_m{0.0};
    // The geometry the cycle runs with: the requested forward distance and the carry heading the
    // set-down search chose (CMB-117B).
    TurnReplaceGeometryConfig geometry;
    std::optional<geometry_msgs::msg::Pose> original_pose;
    std::optional<geometry_msgs::msg::Pose> final_pose;
    SpotCheck spot;
    // Attachment bookkeeping: which half of the cycle the reservation is in.
    bool attach_applied{false};
    bool detach_applied{false};
    // The detach that just ran committed the product to the discard box (not a returned or
    // displaced release). Only then is there no re-track to watch for.
    bool discard_detach{false};
    std::chrono::steady_clock::time_point released_at;
    double retrack_latency_s{-1.0};
    // Re-track watch: from the physical detach on, a thread reads the world state and records the
    // first observation of the product, newer than the detach, standing at the target.
    std::thread watcher;
    std::atomic<bool> stop_watch{false};
    std::atomic<double> first_seen_s{-1.0};
    // Where the re-track watch looks for the product: the spot after a set-down, the original place after a return.
    Eigen::Vector2d watch_xy{Eigen::Vector2d::Zero()};
    std::mutex watch_mutex;
    std::optional<geometry_msgs::msg::Pose> watched_pose;
    // The turn is carried out leg by leg; a retried turn resumes where it stopped.
    std::size_t turn_legs_done{0U};
    // CMB-117B staging: the carry and turn legs, and the held poses already reached (the failure
    // ladder retraces them in reverse).
    bool staged{false};
    std::optional<StagingPoses> staging;
    // The ranked staging spots (best first); a pre-grasp that finds no IK branch for one spot's chain tries the next.
    std::vector<StagingChoice> ranked_spots;
    std::vector<Eigen::Isometry3d> visited;
  };

  void run_cycle(std::shared_ptr<GoalHandle> handle)
  {
    ++goal_generation_;
    operation_generation_ = 0U;
    Cycle cycle;
    cycle.goal = *handle->get_goal();
    cycle.surface = surface_of(cycle.goal.target_surface).value_or(TurnReplaceSurface::kTray);
    TurnReplaceConfig machine_config;
    machine_config.staged = cycle.goal.staged;
    machine_config.discard = cycle.surface == TurnReplaceSurface::kDiscard;
    cycle.staged = cycle.goal.staged;
    machine_config.carry_legs = 3U;  // retract, slide, advance
    machine_config.turn_legs = static_cast<std::size_t>(std::ceil(
        std::abs(static_cast<double>(cycle.goal.turn_deg)) / kTurnLegDeg - 1.0e-9));
    TurnReplaceMachine machine(machine_config);
    auto transition = machine.begin();
    TurnReplaceTransition last = transition;
    auto feedback = std::make_shared<Action::Feedback>();
    bool cancel_forwarded = false;
    while (!machine.terminal()) {
      if (cancel_requested_.load() && !cancel_forwarded) {
        cancel_forwarded = true;
        transition = machine.dispatch(TurnReplaceEvent::kCancelRequested);
        last = transition;
        continue;
      }
      feedback->state = to_string(transition.state);
      feedback->attempt = static_cast<std::uint8_t>(std::min<std::size_t>(transition.attempt, 255U));
      feedback->has_target = cycle.poses.has_value();
      if (cycle.poses) {
        feedback->target_x = cycle.poses->target_xy.x();
        feedback->target_y = cycle.poses->target_xy.y();
      }
      try {
        handle->publish_feedback(feedback);
      } catch (...) {
      }
      RCLCPP_INFO(
        node_->get_logger(), "turn_replace: %s (attempt %zu)%s%s", to_string(transition.state),
        transition.attempt, transition.detail.empty() ? "" : " - ", transition.detail.c_str());
      const StepVerdict verdict = execute(transition, cycle);
      transition = machine.dispatch(verdict.event, verdict.detail);
      if (!transition.accepted) {
        RCLCPP_ERROR(
          node_->get_logger(), "turn_replace machine refused an event: %s", transition.detail.c_str());
        break;
      }
      last = transition;
      if (!verdict.detail.empty()) {
        RCLCPP_INFO(
          node_->get_logger(), "  -> %s: %s",
          verdict.event == TurnReplaceEvent::kSucceeded ? "ok" : "not ok", verdict.detail.c_str());
      }
    }

    stop_retrack_watch(cycle);
    // A last read of the product so the result reports where it ended up.
    std::string detail;
    if (const auto snapshot = read_snapshot(detail); snapshot && cycle.selection) {
      const auto found = snapshot->objects.find(cycle.selection->object_id);
      if (found != snapshot->objects.end()) {
        cycle.final_pose = pose_msg(found->second.pose_in_world);
      }
    }
    auto result = std::make_shared<Action::Result>();
    result->outcome = outcome_of(last.result);
    result->detail = last.detail;
    result->object_held = last.object_held;
    result->product_displaced = last.product_displaced;
    result->reservation_active = last.reservation_active;
    if (cycle.original_pose) {result->original_pose = *cycle.original_pose;}
    if (cycle.final_pose) {
      result->final_pose = *cycle.final_pose;
      result->has_final_pose = true;
    }
    if (cycle.poses) {
      result->target_x = cycle.poses->target_xy.x();
      result->target_y = cycle.poses->target_xy.y();
    }
    result->spot_verdict = to_string(cycle.spot.verdict);
    result->spot_margin_m = cycle.spot.margin_m;
    result->retrack_latency_s = cycle.retrack_latency_s;
    result->placed_surface = static_cast<std::uint8_t>(cycle.surface);
    result->scrapped = last.result == TurnReplaceResult::kDiscarded;
    RCLCPP_INFO(
      node_->get_logger(), "turn_replace finished: %s held=%d displaced=%d - %s",
      to_string(last.result), last.object_held, last.product_displaced, last.detail.c_str());
    try {
      if (last.result == TurnReplaceResult::kCanceled) {
        handle->canceled(result);
      } else {
        handle->succeed(result);
      }
    } catch (const std::exception & error) {
      RCLCPP_WARN(node_->get_logger(), "result could not be delivered: %s", error.what());
    }
    busy_.store(false);
  }

  [[nodiscard]] StepVerdict ok(std::string detail = {}) const
  {
    return StepVerdict{TurnReplaceEvent::kSucceeded, std::move(detail)};
  }
  [[nodiscard]] StepVerdict fail(std::string detail) const
  {
    return StepVerdict{TurnReplaceEvent::kFailed, std::move(detail)};
  }

  [[nodiscard]] StepVerdict execute(const TurnReplaceTransition & t, Cycle & cycle)
  {
    switch (t.state) {
      case TurnReplaceState::kValidate: return do_validate(cycle);
      case TurnReplaceState::kReserve: return do_reserve(cycle);
      case TurnReplaceState::kPreGrasp: return do_pregrasp(cycle);
      case TurnReplaceState::kOpenForApproach:
        return gripper_step(cycle.grasp->open_joint_position_m, 0.0);
      case TurnReplaceState::kApproach:
        return do_approach(cycle);
      case TurnReplaceState::kClose: return do_close(cycle);
      case TurnReplaceState::kAttach: return do_attach(cycle);
      case TurnReplaceState::kLift:
        return staged_held_leg(cycle, cycle.poses->lift, "turn lift");
      case TurnReplaceState::kForward:
        if (cycle.staged) {return do_staged_carry(cycle, t);}
        if (cycle.geometry.carry_via_retract) {return do_surface_carry(cycle);}
        if ((cycle.poses->forward.matrix() - cycle.poses->lift.matrix()).cwiseAbs().maxCoeff() <
          1e-12)
        {
          // A station turn in place: the target is the product's own xy, so the forward carries it
          // nowhere. Skip a zero-length motion; the lift already unloaded it.
          return ok("forward target is the lift pose");
        }
        return motion_step(cycle, cycle.poses->forward, "turn forward", true, false);
      case TurnReplaceState::kRecheckSpot:
        return cycle.staged ? do_staged_recheck(cycle) : do_recheck(cycle);
      case TurnReplaceState::kTurn:
        return cycle.staged ? do_staged_turn(cycle, t) : do_turn(cycle);
      case TurnReplaceState::kDescend:
        return motion_step(cycle, cycle.poses->descended, "turn descend", true, false);
      case TurnReplaceState::kReturnOver:
        if (cycle.staged) {
          // One leg back along the way the product came: the held pose before the last one reached.
          if (cycle.visited.size() < 2U + t.leg) {return fail("no held pose to retrace");}
          return motion_step(
            cycle, cycle.visited[cycle.visited.size() - 2U - t.leg],
            "return leg " + std::to_string(t.leg + 1U), true, false);
        }
        return motion_step(cycle, cycle.poses->return_over, "return over original spot", true, false);
      case TurnReplaceState::kReturnDescend:
        return motion_step(cycle, cycle.poses->return_descended, "return descend", true, false);
      case TurnReplaceState::kRelease:
      case TurnReplaceState::kOpenForEscape:
        return gripper_step(
          t.state == TurnReplaceState::kRelease ? grasp_.maximum_open_joint_position_m :
          cycle.grasp->open_joint_position_m, 0.0);
      case TurnReplaceState::kDetach:
        cycle.watch_xy = t.returning ? cycle.poses->original_xy : cycle.poses->target_xy;
        return do_detach(cycle, t);
      case TurnReplaceState::kRetreat:
        return motion_step(
          cycle, t.returning ? cycle.poses->return_retreat : cycle.poses->retreat, "retreat",
          false, false);
      case TurnReplaceState::kEscapeRetreat:
        return motion_step(cycle, cycle.grasp->poses.world_from_pregrasp_tool0, "escape", false, false, true);
      case TurnReplaceState::kReleaseReservation: return do_release_reservation(cycle, t);
      case TurnReplaceState::kAwaitRetrack: return do_await_retrack(cycle);
      case TurnReplaceState::kIdle:
      case TurnReplaceState::kDone:
        break;
    }
    return fail("state has no work");
  }

  // A surveyed shelf-frame volume's footprint in the planning frame: its corners carried through
  // the shelf transform.
  [[nodiscard]] static Eigen::AlignedBox2d bounds_xy_in_planning(
    const Eigen::AlignedBox3d & bounds, const Eigen::Isometry3d & world_from_shelf)
  {
    Eigen::AlignedBox2d box;
    for (int corner = 0; corner < 8; ++corner) {
      const Eigen::Vector3d p = world_from_shelf * bounds.corner(
        static_cast<Eigen::AlignedBox3d::CornerType>(corner));
      box.extend(Eigen::Vector2d(p.x(), p.y()));
    }
    return box;
  }

  // The tray's usable footprint in the planning frame.
  [[nodiscard]] Eigen::AlignedBox2d tray_bounds(const Eigen::Isometry3d & world_from_shelf) const
  {
    return bounds_xy_in_planning(workcell_.stock_region_in_shelf, world_from_shelf);
  }

  // The support plane (pad top / box rim) of a fixed surface in the planning frame.
  [[nodiscard]] static double surface_world_z(
    const SurfaceManipulationGeometry & surface, const Eigen::Isometry3d & world_from_shelf)
  {
    const Eigen::Vector3d centre = surface.usable_bounds_in_shelf.center();
    return (world_from_shelf * Eigen::Vector3d(
             centre.x(), centre.y(), surface.support_z_m)).z();
  }

  [[nodiscard]] double footprint_radius(const TrackedObject & object) const
  {
    using restocker_world_state::ProductClass;
    CatalogProductClass cls = CatalogProductClass::Can;
    switch (object.product_class) {
      case ProductClass::Can: cls = CatalogProductClass::Can; break;
      case ProductClass::SmallBottle: cls = CatalogProductClass::SmallBottle; break;
      case ProductClass::LargeBottle: cls = CatalogProductClass::LargeBottle; break;
      case ProductClass::ContourBottle: cls = CatalogProductClass::ContourBottle; break;
      case ProductClass::Box: cls = CatalogProductClass::Box; break;
      case ProductClass::Unknown: return 0.06;
    }
    const auto resolved = catalog_->resolve(cls, object.sku);
    if (!resolved) {
      return 0.06;
    }
    const auto & dims = resolved.value().primitive.dimensions;
    if (resolved.value().primitive.type == shape_msgs::msg::SolidPrimitive::BOX && dims.size() >= 2U) {
      return 0.5 * std::hypot(dims[0], dims[1]);
    }
    return dims.size() >= 2U ? dims[1] : 0.06;
  }

  [[nodiscard]] std::vector<TrayFootprint> other_tray_products(
    const WorldStateSnapshot & snapshot, ObjectId self, const Eigen::Isometry3d & world_from_shelf)
  const
  {
    const rclcpp::Time now = node_->now();
    std::vector<TrayFootprint> others;
    const Eigen::Isometry3d shelf_from_world = world_from_shelf.inverse();
    for (const auto & [id, object] : snapshot.objects) {
      if (id.value == self.value ||
        object.tracking_state != restocker_world_state::TrackingState::Tracked ||
        object.grasp_state != GraspState::Free)
      {
        continue;
      }
      if (!neighbour_is_fresh((now - object.observation_time).seconds(), neighbour_max_age_s_)) {
        continue;  // not seen for long: carried away, or not evidence of what stands there now
      }
      const Eigen::Vector3d in_shelf = shelf_from_world * object.pose_in_world.translation();
      if (!workcell_.stock_region_in_shelf.contains(in_shelf)) {
        continue;  // on a lane or elsewhere: not a tray product
      }
      others.push_back(
        TrayFootprint{
          object.source_object_id, object.pose_in_world.translation().head<2>(),
          footprint_radius(object)});
    }
    for (const auto & extra : staging_obstacles(
        untracked_declared_neighbours(declared_footprints(snapshot, shelf_from_world), tracked_source_ids(snapshot))))
    {
      others.push_back(extra);
    }
    // A product the world state carries in a lane is not a tray occupant, whatever its old pose.
    return without_lane_members(others, lane_member_source_ids(snapshot));
  }

  // CMB-126: every tracked product except the one in hand, wherever it stands. The station pad must
  // be empty of all of them; the tray-only age filter and stock-region test do not apply, because a
  // product on the pad is still an obstacle and was never a tray product.
  [[nodiscard]] std::vector<TrayFootprint> all_other_products(
    const WorldStateSnapshot & snapshot, ObjectId self) const
  {
    std::vector<TrayFootprint> others;
    std::set<std::string> tracked;
    for (const auto & [id, object] : snapshot.objects) {
      tracked.insert(object.source_object_id);
      if (id.value == self.value ||
        object.tracking_state == restocker_world_state::TrackingState::Removed)
      {
        continue;
      }
      others.push_back(
        TrayFootprint{
          object.source_object_id, object.pose_in_world.translation().head<2>(),
          footprint_radius(object)});
    }
    for (const auto & product : declared_products_) {
      if (tracked.count(product.source_object_id) != 0U) {continue;}
      others.push_back(
        TrayFootprint{product.source_object_id, product.position.head<2>(), product.radius_m});
    }
    // A product the world state carries in a lane cannot occupy the pad, whatever its old pose.
    return without_lane_members(others, lane_member_source_ids(snapshot));
  }

  // Makes one ranked staging spot the cycle's: the common legs of the cycle read cycle.poses, the staged legs
  // cycle.staging.
  void apply_staging_choice(Cycle & cycle, const StagingChoice & choice)
  {
    cycle.staging = choice.poses;
    TurnReplacePoses common;
    common.grasp = cycle.staging->grasp;
    common.lift = cycle.staging->lift;
    common.forward = cycle.staging->advance;
    common.turned = cycle.staging->turned;
    common.descended = cycle.staging->descended;
    common.retreat = cycle.staging->retreat;
    common.return_over = cycle.staging->lift;
    common.return_descended = cycle.staging->return_descended;
    common.return_retreat = cycle.staging->return_descended;
    common.return_retreat.translation() -= staging_.retreat_m * Eigen::Vector3d(
      cycle.staging->approach_xy.x(), cycle.staging->approach_xy.y(), 0.0);
    common.set_down_approach_xy = cycle.staging->turned_approach_xy;
    common.original_xy = cycle.staging->original_xy;
    common.target_xy = cycle.staging->spot_xy;
    cycle.poses = common;
    cycle.spot.verdict = SpotVerdict::kFree;
    cycle.spot.margin_m = choice.margin_m;
    RCLCPP_INFO(
      node_->get_logger(), "staging spot (%.3f, %.3f), margin %.3f m, carry via the aisle",
      cycle.staging->spot_xy.x(), cycle.staging->spot_xy.y(), cycle.spot.margin_m);
  }

  // The tray products a STAGED cycle must keep clear of: every product the world state knows in the stock region,
  // observed or not. Only a positive departure drops one (removed, attached/carried away, reserved by another task,
  // standing outside the stock region); a stale observation never does (supervisor decision, CMB-117B).
  [[nodiscard]] std::vector<TrayFootprint> staging_neighbours(
    const WorldStateSnapshot & snapshot, ObjectId self, const Eigen::Isometry3d & world_from_shelf) const
  {
    const rclcpp::Time now = node_->now();
    const Eigen::Isometry3d shelf_from_world = world_from_shelf.inverse();
    std::vector<StagingNeighbour> entries;
    for (const auto & [id, object] : snapshot.objects) {
      if (id.value == self.value) {continue;}
      StagingNeighbour entry;
      entry.id = object.source_object_id;
      entry.center = object.pose_in_world.translation().head<2>();
      entry.radius_m = footprint_radius(object);
      entry.observation_age_s = (now - object.observation_time).seconds();
      entry.removed = object.tracking_state == restocker_world_state::TrackingState::Removed;
      entry.carried_away = object.grasp_state != GraspState::Free;
      entry.reserved_by_other_task = snapshot.active_reservation &&
        snapshot.active_reservation->object_id.value == id.value;
      entry.outside_stock_region = !workcell_.stock_region_in_shelf.contains(
        shelf_from_world * object.pose_in_world.translation());
      entries.push_back(std::move(entry));
    }
    for (auto & extra : untracked_declared_neighbours(declared_footprints(snapshot, shelf_from_world), tracked_source_ids(snapshot))) {
      entries.push_back(std::move(extra));
    }
    // A lane member is not a tray neighbour for the staging search or the closed hand, whatever
    // its old pose.
    return without_lane_members(staging_obstacles(entries), lane_member_source_ids(snapshot));
  }

  // The scenario-declared products as footprints (stock-region flag from the shelf frame), and the source ids the snapshot
  // carries (those are tracked: their tracked pose replaces the seed).
  [[nodiscard]] std::vector<DeclaredProductFootprint> declared_footprints(
    const WorldStateSnapshot &, const Eigen::Isometry3d & shelf_from_world) const
  {
    std::vector<DeclaredProductFootprint> out;
    for (const auto & product : declared_products_) {
      out.push_back(
        DeclaredProductFootprint{
          product.source_object_id, product.position.head<2>(), product.radius_m,
          workcell_.stock_region_in_shelf.contains(shelf_from_world * product.position)});
    }
    return out;
  }

  // CMB-126: a product on the station pad stands outside the stock region, so selection needs the
  // pad as a second source region; a source whose class is unnamed also needs the envelope the
  // caller can bound it with. Both are absent on the tray path, which is unchanged. The region
  // carries the pad's settle floor from the survey (pad top minus the stock tray's settle
  // tolerance), so a product seated a fraction of a millimetre into the pad is still on the pad.
  void apply_surface_selection(SelectionConfig & config, TurnReplaceSurface surface) const
  {
    if (surface == TurnReplaceSurface::kTray) {return;}
    if (const auto * station = find_surface(workcell_, kInspectionStationSurfaceId)) {
      config.station_source_region_in_shelf = station->usable_bounds_in_shelf;
    }
    if (station_unknown_source_radius_m_ > 0.0 && station_unknown_source_height_m_ > 0.0) {
      config.unknown_anchor_source_envelope =
        CylinderEnvelope{station_unknown_source_radius_m_, station_unknown_source_height_m_};
    }
  }

  [[nodiscard]] static std::set<std::string> tracked_source_ids(const WorldStateSnapshot & snapshot)
  {
    std::set<std::string> ids;
    for (const auto & [id, object] : snapshot.objects) {
      (void)id;
      ids.insert(object.source_object_id);
    }
    return ids;
  }

  // CMB-126: the source ids the world state carries in a lane's contents. A placement commits the
  // lane membership before the next lane look refreshes the pose, so a placed product can still
  // carry its old pad/tray pose; the lane membership is authoritative for occupancy.
  [[nodiscard]] static std::set<std::string> lane_member_source_ids(
    const WorldStateSnapshot & snapshot)
  {
    std::set<std::string> ids;
    for (const auto & [lane_id, lane] : snapshot.lanes) {
      (void)lane_id;
      for (const auto & object_id : lane.contents) {
        const auto found = snapshot.objects.find(object_id);
        if (found != snapshot.objects.end()) {
          ids.insert(found->second.source_object_id);
        }
      }
    }
    return ids;
  }

  [[nodiscard]] StepVerdict do_validate(Cycle & cycle)
  {
    const auto refuse = [](std::string detail) {
        return StepVerdict{TurnReplaceEvent::kRefused, std::move(detail)};
      };
    if (!surface_of(cycle.goal.target_surface)) {
      return refuse(
        "unknown target_surface " + std::to_string(cycle.goal.target_surface));
    }
    cycle.turn_rad = static_cast<double>(cycle.goal.turn_deg) * 3.14159265358979323846 / 180.0;
    cycle.forward_m = cycle.goal.forward_m > 0.0F ? static_cast<double>(cycle.goal.forward_m) :
      geometry_.forward_m;
    if (cycle.staged && cycle.surface != TurnReplaceSurface::kTray) {
      return refuse("staged cycles are tray-only");
    }
    if (cycle.surface != TurnReplaceSurface::kTray) {
      // The surface pose comes from the survey, not from the goal: these fields stay tray-only.
      if (cycle.goal.has_target || std::abs(cycle.goal.target_x) > 1.0e-9 ||
        std::abs(cycle.goal.target_y) > 1.0e-9)
      {
        return refuse("target_x/y are tray-only; a fixed surface takes its centre from the survey");
      }
      // A fixed surface is turned in place; its target is the surveyed centre.
      cycle.forward_m = 0.0;
    }
    if (cycle.staged) {
      if (const auto bad = validate_staging_request(cycle.goal.turn_deg, staging_)) {
        return refuse(*bad);
      }
    } else if (const auto bad = validate_turn_request(
        cycle.goal.turn_deg, cycle.forward_m, geometry_, cycle.surface))
    {
      return refuse(*bad);
    }
    std::string detail;
    cycle.snapshot = read_snapshot(detail);
    if (!cycle.snapshot) {
      return fail(detail);
    }
    // Resolve the product.
    std::optional<ObjectId> object_id;
    for (const auto & [id, object] : cycle.snapshot->objects) {
      if ((cycle.goal.object_id != 0U && id.value == cycle.goal.object_id) ||
        (cycle.goal.object_id == 0U && object.source_object_id == cycle.goal.source_object_id))
      {
        object_id = id;
      }
    }
    if (!object_id) {
      return refuse("no such product in the world state");
    }
    try {
      const auto transform = tf_buffer_->lookupTransform(
        planning_frame_, workcell_root_frame_, tf2::TimePointZero, tf2::durationFromSec(3.0));
      cycle.world_from_shelf = tf2::transformToEigen(transform.transform);
    } catch (const tf2::TransformException & error) {
      return fail(std::string("planning frame to shelf transform unavailable: ") + error.what());
    }
    // The ordinary selection rules decide whether this product may be handled at all: boxes,
    // unknown classes, tilted products, products outside the tray, products with another product
    // ahead of them in the feed queue are all refused there, exactly as for a transfer.
    auto config = selection_;
    config.now = node_->now();
    apply_surface_selection(config, cycle.surface);
    const auto selected = select_task_pair(
      *cycle.snapshot, *catalog_, workcell_, cycle.world_from_shelf, config,
      SelectionRequest{
        *object_id, restocker_world_state::LaneId{cycle.goal.anchor_lane_id}, true});
    if (!selected) {
      return refuse("selection refuses this product: " + selected.error().detail);
    }
    cycle.selection = selected.value();
    const auto & object = cycle.snapshot->objects.at(*object_id);
    cycle.object_pose_at_grasp = object.pose_in_world;
    cycle.original_pose = pose_msg(object.pose_in_world);

    auto authority = grasp_;
    authority.current_rail_position_m = cycle.snapshot->robot.rail_position;
    const auto batch = generate_grasp_candidate_batch(
      *cycle.snapshot, *cycle.selection, gripper_geometry_.jaw,
      gripper_geometry_.tool0_from_grasp_center, authority, config.now,
      config.maximum_object_age, config.maximum_robot_age, config.maximum_future_skew);
    if (!batch) {
      return refuse("no grasp: " + batch.error().detail);
    }
    // The candidate that reaches straight out from the carriage: "toward the robot" is its retract
    // direction, and a sideways or backward grasp has no free tray in that direction.
    const GraspCandidate * best = nullptr;
    for (const auto & candidate : batch.value().candidates) {
      if (best == nullptr || candidate.score.rear_access_penalty < best->score.rear_access_penalty ||
        (candidate.score.rear_access_penalty == best->score.rear_access_penalty &&
        candidate.score.total < best->score.total))
      {
        best = &candidate;
      }
    }
    if (best == nullptr || best->score.rear_access_penalty > 0.25) {
      return refuse("no side grasp reaches straight out from the carriage for this product");
    }
    cycle.grasp = *best;
    cycle.tray_bounds = tray_bounds(cycle.world_from_shelf);
    cycle.surface_bounds = cycle.tray_bounds;
    {
      // The closed hand at the grasp, from the observed poses of every tray product: a row mate within the margin
      // of a finger touches it at the first held leg (pilot 2, 006_01), so the cycle is refused before it moves.
      const Eigen::Isometry3d centre0 =
        best->poses.world_from_grasp_tool0 * gripper_geometry_.tool0_from_grasp_center;
      const Eigen::Vector3d approach = centre0.linear().col(2);
      ClosedHandConfig closed;
      const double hold_joint = std::min(best->hold_joint_position_m, best->planning_hold_joint_position_m);
      closed.inner_half_m = 0.5 * (gripper_geometry_.jaw.inner_gap_at_zero_m + 2.0 * hold_joint);
      closed.thickness_m = geometry_.finger_outer_half_m - geometry_.finger_inner_half_m;
      closed.half_length_m = geometry_.finger_half_length_m;
      closed.margin_m = closed_hand_margin_m_;
      const auto hand = check_closed_hand(
        centre0.translation().head<2>(), Eigen::Vector2d(approach.x(), approach.y()),
        staging_neighbours(*cycle.snapshot, *object_id, cycle.world_from_shelf), closed);
      if (hand.verdict != SpotVerdict::kFree) {
        return refuse("closed hand at the grasp: " + hand.detail);
      }
    }
    if (cycle.surface != TurnReplaceSurface::kTray) {
      // CMB-126: the fixed surfaces. Their pose, footprint and support height come from the
      // workcell survey by name; the goal only names which one.
      const char * surface_id = surface_id_for(cycle.surface);
      const SurfaceManipulationGeometry * surface = find_surface(workcell_, surface_id);
      if (surface == nullptr) {
        return refuse(
          std::string("the workcell geometry has no '") + surface_id +
          "' block, so this surface has no pose");
      }
      cycle.surface_bounds = bounds_xy_in_planning(
        surface->usable_bounds_in_shelf, cycle.world_from_shelf);
      const Eigen::Vector3d surface_centre = surface->usable_bounds_in_shelf.center();
      const double support_z = surface_world_z(*surface, cycle.world_from_shelf);
      const Eigen::Vector3d target_world = cycle.world_from_shelf * Eigen::Vector3d(
        surface_centre.x(), surface_centre.y(), surface->support_z_m);
      // The grasp centre sits `axial_offset` above the product's mid-height; the set-down base is
      // that same offset above the new support, so the product's base lands on the surface.
      const double half_height = 0.5 * cycle.selection->product_envelope.height_m;
      const double axial_offset =
        best->poses.world_from_grasp_center.translation().z() -
        object.pose_in_world.translation().z();
      // A source already inside the pad is a turn: it turns in place where it stands, so the
      // product never has to be shifted onto the pad centre (a few-millimetre lateral correction
      // still sweeps the closed fingers through it during the pre-grasp proof). A source outside
      // the pad is a place: it is carried to the surveyed pad centre.
      const Eigen::Vector2d source_xy = object.pose_in_world.translation().head<2>();
      const bool source_on_pad = cycle.surface == TurnReplaceSurface::kInspectionStation &&
        cycle.surface_bounds.contains(source_xy);
      TurnReplaceGeometryConfig surface_geometry = geometry_;
      surface_geometry.surface = cycle.surface;
      // The discard and a station place use the retract -> slide -> advance carry; a turn in
      // place does not need it. The place's long lateral carry and a turn's correction would
      // otherwise sweep the closed fingers through the product still in the pre-grasp scene.
      surface_geometry.carry_via_retract =
        cycle.surface == TurnReplaceSurface::kDiscard || !source_on_pad;
      surface_geometry.set_down_target_xy =
        source_on_pad ? source_xy : Eigen::Vector2d(target_world.x(), target_world.y());
      surface_geometry.set_down_base_z_m = support_z + half_height + axial_offset;
      if (cycle.surface == TurnReplaceSurface::kInspectionStation && !source_on_pad) {
        // The carry from the tray to the pad crosses the tray row, where the 0.29 m bottle stands
        // taller than the pad-referenced carry. Raise it above every catalogue product.
        const double tray_surface_z = object.pose_in_world.translation().z() - half_height;
        double tallest_catalogue_m = 0.0;
        for (const auto & [key, entry] : catalog_->entries()) {
          (void)key;
          const auto & primitive = entry.primitive;
          const auto & dimensions = primitive.dimensions;
          double height_m = 0.0;
          if (primitive.type == shape_msgs::msg::SolidPrimitive::BOX && dimensions.size() >= 3U) {
            height_m = dimensions[2];
          } else if (dimensions.size() >= 2U) {
            height_m = dimensions[1];
          }
          tallest_catalogue_m = std::max(tallest_catalogue_m, height_m);
        }
        surface_geometry.minimum_carry_z_m = tray_surface_z + tallest_catalogue_m +
          half_height + axial_offset + kStationPlaceCarryClearanceM;
      }
      const auto poses = build_turn_replace_poses(
        best->poses.world_from_grasp_tool0, gripper_geometry_.tool0_from_grasp_center,
        cycle.turn_rad, surface_geometry);
      if (!poses) {
        return refuse("the legs to the fixed surface could not be derived from the grasp");
      }
      const std::vector<TrayFootprint> others =
        cycle.surface == TurnReplaceSurface::kInspectionStation ?
        all_other_products(*cycle.snapshot, *object_id) : std::vector<TrayFootprint>{};
      const auto spot = check_target_surface(
        *poses, cycle.selection->product_envelope.radius_m, others, cycle.surface_bounds,
        surface_geometry);
      if (spot.verdict != SpotVerdict::kFree) {
        return refuse(spot.detail);
      }
      cycle.geometry = surface_geometry;
      cycle.poses = *poses;
      cycle.spot = spot;
      RCLCPP_INFO(
        node_->get_logger(), "%s target (%.3f, %.3f), support z %.3f, margin %.3f m",
        to_string(cycle.surface), poses->target_xy.x(), poses->target_xy.y(), support_z,
        spot.margin_m);
      return ok(
        std::string(to_string(cycle.surface)) + " surface free, margin " +
        std::to_string(spot.margin_m) + " m");
    }
    if (cycle.staged && cycle.goal.has_target) {
      // Put a staged product back: the legs from where it stands to the named slot, unturned, at the packed gap.
      const auto slot = Eigen::Vector2d(cycle.goal.target_x, cycle.goal.target_y);
      const auto back = evaluate_staging_spot(
        best->poses.world_from_grasp_tool0, gripper_geometry_.tool0_from_grasp_center, slot, cycle.turn_rad,
        cycle.selection->product_envelope.radius_m,
        staging_neighbours(*cycle.snapshot, *object_id, cycle.world_from_shelf), cycle.tray_bounds, staging_,
        staging_.return_gap_m);
      if (!back) {
        return refuse("the slot (" + std::to_string(slot.x()) + ", " + std::to_string(slot.y()) +
               ") cannot be returned to: taken, outside the tray, or not reachable by a clear carry");
      }
      cycle.ranked_spots = {*back};
      apply_staging_choice(cycle, cycle.ranked_spots.front());
      return ok("slot free, margin " + std::to_string(back->margin_m) + " m");
    }
    if (cycle.staged) {
      const auto staging_search = choose_staging_spot(
        best->poses.world_from_grasp_tool0, gripper_geometry_.tool0_from_grasp_center,
        cycle.turn_rad, cycle.selection->product_envelope.radius_m,
        staging_neighbours(*cycle.snapshot, *object_id, cycle.world_from_shelf), cycle.tray_bounds,
        staging_);
      if (!staging_search.choice) {
        return refuse(staging_search.refusal_detail);
      }
      cycle.ranked_spots = staging_search.ranked;
      if (cycle.ranked_spots.empty()) {cycle.ranked_spots.push_back(*staging_search.choice);}
      apply_staging_choice(cycle, cycle.ranked_spots.front());
      return ok("staging spot found, margin " + std::to_string(cycle.spot.margin_m) + " m");
    }
    const auto search = choose_set_down(
      best->poses.world_from_grasp_tool0, gripper_geometry_.tool0_from_grasp_center,
      cycle.turn_rad, cycle.forward_m, cycle.selection->product_envelope.radius_m,
      other_tray_products(*cycle.snapshot, *object_id, cycle.world_from_shelf), cycle.tray_bounds,
      geometry_);
    if (!search.choice) {
      return refuse(search.refusal_detail);
    }
    cycle.geometry = geometry_;
    cycle.geometry.forward_m = search.choice->forward_m;
    cycle.geometry.carry_heading_deg = search.choice->heading_deg;
    cycle.poses = search.choice->poses;
    cycle.spot = search.choice->spot;
    RCLCPP_INFO(
      node_->get_logger(), "set-down spot: %.0f mm at %+.0f deg from straight (margin %.3f m)",
      cycle.geometry.forward_m * 1000.0, cycle.geometry.carry_heading_deg, cycle.spot.margin_m);
    return ok("target spot free, margin " + std::to_string(cycle.spot.margin_m) + " m");
  }

  [[nodiscard]] StepVerdict do_reserve(Cycle & cycle)
  {
    // A fresh snapshot: the reservation is bound to the revisions it was selected against.
    std::string detail;
    const auto snapshot = read_snapshot(detail);
    if (!snapshot) {
      return fail(detail);
    }
    auto config = selection_;
    config.now = node_->now();
    apply_surface_selection(config, cycle.surface);
    const auto selected = select_task_pair(
      *snapshot, *catalog_, workcell_, cycle.world_from_shelf, config,
      SelectionRequest{cycle.selection->object_id, cycle.selection->lane_id, true});
    if (!selected) {
      return fail("selection no longer holds: " + selected.error().detail);
    }
    cycle.selection = selected.value();
    cycle.snapshot = *snapshot;
    auto request = make_reserve_task_request(
      *snapshot, *cycle.selection, "turn-replace-" + std::to_string(goal_generation_));
    if (!request) {
      return fail("reserve request: " + to_string(request.error().code));
    }
    auto promise = std::make_shared<std::promise<
        AsyncServiceCompletion<WorldStateAsyncPort::ReserveTask::Response>>>();
    auto future = promise->get_future();
    auto shared_request = std::make_shared<WorldStateAsyncPort::ReserveTask::Request>(request.value());
    const auto sent = world_state_->reserve_task(
      next_correlation(), shared_request,
      [promise](AsyncServiceCompletion<WorldStateAsyncPort::ReserveTask::Response> completion) {
        promise->set_value(std::move(completion));
      });
    if (!sent) {
      return fail("reserve refused: " + sent.detail);
    }
    if (future.wait_for(5s) != std::future_status::ready) {
      (void)world_state_->remove_pending_request(*sent.handle);
      return fail("reserve timed out");
    }
    const auto completion = future.get();
    if (!completion.has_response()) {
      return fail("reserve transport: " + completion.transport_error);
    }
    auto capability = validate_reserve_task_response(*shared_request, *snapshot, *completion.response);
    if (!capability) {
      release_unaccepted_grant(*completion.response);
      return fail("reserve refused by the world state: " + capability.error().detail);
    }
    cycle.reservation = std::move(capability.value());
    return ok("reservation " + std::to_string(cycle.reservation->reservation.reservation_id));
  }

  // A grant the executor refused is still a live reservation in the world state; cancel it so it
  // cannot block the next task.
  void release_unaccepted_grant(const WorldStateAsyncPort::ReserveTask::Response & response)
  {
    const auto release = make_release_of_unaccepted_grant(
      response, "turn-replace-unaccepted-" + std::to_string(goal_generation_));
    if (!release) {
      return;
    }
    auto promise = std::make_shared<std::promise<
        AsyncServiceCompletion<WorldStateAsyncPort::ReleaseReservation::Response>>>();
    auto future = promise->get_future();
    const auto sent = world_state_->release_reservation(
      next_correlation(),
      std::make_shared<WorldStateAsyncPort::ReleaseReservation::Request>(*release),
      [promise](AsyncServiceCompletion<WorldStateAsyncPort::ReleaseReservation::Response> c) {
        promise->set_value(std::move(c));
      });
    if (!sent) {
      RCLCPP_ERROR(node_->get_logger(), "could not release an unaccepted grant: %s", sent.detail.c_str());
      return;
    }
    if (future.wait_for(5s) != std::future_status::ready) {
      (void)world_state_->remove_pending_request(*sent.handle);
      RCLCPP_ERROR(node_->get_logger(), "release of an unaccepted grant timed out");
      return;
    }
    const auto completion = future.get();
    if (!completion.has_response() ||
      completion.response->status.code != restocker_interfaces::msg::WorldStateOperationStatus::OK)
    {
      RCLCPP_ERROR(node_->get_logger(), "release of an unaccepted grant was not acknowledged");
    }
  }

  [[nodiscard]] MotionGoal base_goal(const Eigen::Isometry3d & target, const std::string & label) const
  {
    MotionGoal goal;
    goal.planning_frame_from_tool0 = target;
    goal.planning_time = planning_time_;
    goal.label = label;
    return goal;
  }

  [[nodiscard]] StepVerdict motion_verdict(const MotionCompletion & completion) const
  {
    if (completion.outcome == MotionOutcome::kSucceeded) {
      return ok();
    }
    return fail(
      std::string(motion_outcome_name(completion.outcome)) + ": " + completion.detail);
  }

  // The pre-grasp of a staged cycle tries the ranked spots in turn: a spot whose carry and turn no IK branch can
  // prove is not a failure of the cycle, the next one may be reachable (CMB-117B decline analysis). The
  // cycle is declined only when every ranked spot found no branch. Nothing moves in between.
  [[nodiscard]] StepVerdict do_pregrasp(Cycle & cycle)
  {
    StepVerdict verdict = do_pregrasp_once(cycle);
    for (std::size_t index = 1U;
      cycle.staged && verdict.event == TurnReplaceEvent::kDeclined && index < cycle.ranked_spots.size();
      ++index)
    {
      RCLCPP_INFO(
        node_->get_logger(), "no IK branch proves the carry and turn at that spot; trying the next ranked spot");
      apply_staging_choice(cycle, cycle.ranked_spots[index]);
      verdict = do_pregrasp_once(cycle);
    }
    return verdict;
  }

  [[nodiscard]] StepVerdict do_pregrasp_once(Cycle & cycle)
  {
    MotionGoal goal = base_goal(cycle.grasp->poses.world_from_pregrasp_tool0, "turn pre-grasp");
    goal.path = MotionPathKind::kFreeSpace;
    goal.reset_planning_interface_before_plan = true;
    goal.required_linear_continuation_pose = cycle.grasp->poses.world_from_grasp_tool0;
    goal.required_linear_continuation_gripper_joint_position_m = cycle.grasp->open_joint_position_m;
    goal.required_linear_continuation_vertical_margin_m = pregrasp_margin_m_;
    // The held product leaves along the turn lift and forward legs; prove the first of them from
    // this branch before committing to it.
    goal.required_postcontinuation_linear_retract_pose = cycle.poses->lift;
    goal.required_postcontinuation_linear_egress_pose = cycle.poses->forward;
    goal.required_postcontinuation_gripper_joint_position_m =
      cycle.grasp->planning_hold_joint_position_m;
    if (cycle.geometry.carry_via_retract) {
      // Prove the retract before the lateral move; the straight lateral line would sweep the
      // closed fingers through the product, which is still a scene object during this proof.
      // The station place and the station turn use the same order as the discard.
      goal.required_postcontinuation_linear_egress_pose = cycle.poses->carry_retract;
      goal.required_postcontinuation_extra_poses = {
        cycle.poses->carry_slide, cycle.poses->forward, cycle.poses->descended};
    }
    if (cycle.surface == TurnReplaceSurface::kInspectionStation &&
      !cycle.geometry.carry_via_retract)
    {
      // A station turn in place: the same branch must also carry every 15 degree leg and the
      // set-down. Without this proof the branch chosen for the approach/lift can self-collide
      // mid-turn (B13: forearm_link against gripper at 93% of the third leg).
      const std::size_t legs = static_cast<std::size_t>(std::ceil(
          std::abs(static_cast<double>(cycle.goal.turn_deg)) / kTurnLegDeg - 1.0e-9));
      for (std::size_t leg = 0U; leg < legs; ++leg) {
        const auto pose = build_turn_replace_poses(
          cycle.grasp->poses.world_from_grasp_tool0, gripper_geometry_.tool0_from_grasp_center,
          cycle.turn_rad * static_cast<double>(leg + 1U) / static_cast<double>(legs),
          cycle.geometry);
        if (!pose) {
          return fail("turn leg could not be derived for the continuation proof");
        }
        goal.required_postcontinuation_extra_poses.push_back(pose->turned);
      }
      if (legs > 0U) {
        goal.required_postcontinuation_extra_poses.push_back(cycle.poses->descended);
      }
    }
    if (cycle.staged && cycle.staging) {
      // CMB-117B: the same IK branch must also carry the slide, the advance, every turn leg, the set-down
      // and the retreat (the gate showed the failures there), or the cycle is declined before anything moves.
      goal.required_postcontinuation_linear_retract_pose = cycle.staging->lift;
      goal.required_postcontinuation_linear_egress_pose = cycle.staging->retract;
      goal.required_postcontinuation_extra_poses = {cycle.staging->slide, cycle.staging->advance};
      const std::size_t legs = static_cast<std::size_t>(std::ceil(
          std::abs(static_cast<double>(cycle.goal.turn_deg)) / kTurnLegDeg - 1.0e-9));
      for (std::size_t leg = 0U; leg < legs; ++leg) {
        const auto pose = staging_turn_pose(
          cycle.staging->grasp, gripper_geometry_.tool0_from_grasp_center, *cycle.staging,
          cycle.turn_rad, static_cast<double>(leg + 1U) / static_cast<double>(legs));
        if (!pose) {return fail("turn leg could not be derived");}
        goal.required_postcontinuation_extra_poses.push_back(*pose);
      }
      goal.required_postcontinuation_extra_poses.push_back(cycle.staging->descended);
      goal.required_postcontinuation_extra_poses.push_back(cycle.staging->retreat);
    }
    goal.free_space_plan_candidates = 4U;
    const auto verdict = motion_verdict(run_motion(std::move(goal)));
    if (cycle.staged && verdict.event != TurnReplaceEvent::kSucceeded &&
      verdict.detail.find("none was retained") != std::string::npos)
    {
      return StepVerdict{TurnReplaceEvent::kDeclined, verdict.detail};
    }
    return verdict;
  }

  // A held straight leg of a staged cycle; the pose reached is remembered for the ladder.
  [[nodiscard]] StepVerdict staged_held_leg(
    Cycle & cycle, const Eigen::Isometry3d & target, const std::string & label)
  {
    const auto verdict = motion_step(cycle, target, label, true, false);
    if (cycle.staged && verdict.event == TurnReplaceEvent::kSucceeded) {
      cycle.visited.push_back(target);
    }
    return verdict;
  }

  [[nodiscard]] StepVerdict do_staged_carry(Cycle & cycle, const TurnReplaceTransition & t)
  {
    const std::array<const Eigen::Isometry3d *, 3> legs{
      &cycle.staging->retract, &cycle.staging->slide, &cycle.staging->advance};
    if (t.leg >= legs.size()) {return fail("carry leg out of range");}
    static const char * const names[] = {"carry retract", "carry slide", "carry advance"};
    return staged_held_leg(cycle, *legs[t.leg], names[t.leg]);
  }

  // CMB-126: a fixed-surface carry is retract -> slide -> advance, not one lateral line. The
  // retract clears the closed fingers from the product before the sideways move; the last leg
  // lands the product over the station pad centre or the box interior centre. The tray keeps its
  // single forward carry.
  [[nodiscard]] StepVerdict do_surface_carry(Cycle & cycle)
  {
    const std::string prefix = std::string(to_string(cycle.surface)) + " carry ";
    const std::array<std::pair<std::string, const Eigen::Isometry3d *>, 3> legs{{
      {prefix + "retract", &cycle.poses->carry_retract},
      {prefix + "slide", &cycle.poses->carry_slide},
      {prefix + "advance", &cycle.poses->forward}}};
    for (const auto & [label, pose] : legs) {
      const auto verdict = motion_step(cycle, *pose, label, true, false);
      if (verdict.event != TurnReplaceEvent::kSucceeded) {
        return verdict;
      }
    }
    return ok(prefix + "complete");
  }

  [[nodiscard]] StepVerdict do_staged_turn(Cycle & cycle, const TurnReplaceTransition & t)
  {
    const auto pose = staging_turn_pose(
      cycle.staging->grasp, gripper_geometry_.tool0_from_grasp_center, *cycle.staging,
      cycle.turn_rad, static_cast<double>(t.leg + 1U) / static_cast<double>(t.leg_count));
    if (!pose) {return fail("turn leg could not be derived");}
    return staged_held_leg(cycle, *pose, "staged turn leg " + std::to_string(t.leg + 1U));
  }

  // The staging spot against a fresh snapshot, with the product in the air: the turned hand, the
  // withdrawal and the product's own footprint against every other tray product.
  [[nodiscard]] StepVerdict do_staged_recheck(Cycle & cycle)
  {
    std::string detail;
    const auto snapshot = read_snapshot(detail);
    if (!snapshot) {
      return StepVerdict{TurnReplaceEvent::kFailed, detail};
    }
    cycle.snapshot = *snapshot;
    const auto others = staging_neighbours(*snapshot, cycle.selection->object_id, cycle.world_from_shelf);
    const double radius = cycle.selection->product_envelope.radius_m;
    for (const auto & other : others) {
      const double gap = (other.center - cycle.staging->spot_xy).norm() - other.radius_m - radius;
      if (gap < staging_.carry_gap_m) {
        return StepVerdict{
          TurnReplaceEvent::kRefused, "a product now stands at the staging spot (" + other.id + ")"};
      }
    }
    const auto turn = check_hand_turn(
      cycle.staging->spot_xy, cycle.staging->approach_xy, cycle.turn_rad, others, staging_);
    if (turn.verdict != SpotVerdict::kFree) {
      return StepVerdict{TurnReplaceEvent::kRefused, "the turned hand is no longer clear: " + turn.detail};
    }
    const auto feed = check_feed_lanes(
      cycle.staging->spot_xy, radius, -cycle.staging->approach_xy, others, staging_);
    if (feed.verdict != SpotVerdict::kFree) {
      return StepVerdict{TurnReplaceEvent::kRefused, "the spot would block a feed lane: " + feed.detail};
    }
    const auto retreat = check_hand_retreat(
      cycle.staging->spot_xy, cycle.staging->turned_approach_xy, others, staging_);
    if (retreat.verdict != SpotVerdict::kFree) {
      return StepVerdict{TurnReplaceEvent::kRefused, "the withdrawal is no longer clear: " + retreat.detail};
    }
    cycle.spot.verdict = SpotVerdict::kFree;
    cycle.spot.margin_m = std::min(turn.margin_m, retreat.margin_m);
    return ok("staging spot still free, margin " + std::to_string(cycle.spot.margin_m) + " m");
  }

  // One straight segment. `held` bounds the held product's tilt; `escape` is the scoped contact
  // allowance of a grasp escape (the jaws closed on a product that is not held): the target's
  // contact with the finger links is tolerated, nothing else.
  [[nodiscard]] StepVerdict motion_step(
    Cycle & cycle, const Eigen::Isometry3d & target, const std::string & label, bool held,
    bool approach, bool escape = false)
  {
    (void)approach;
    MotionGoal goal = base_goal(target, label);
    goal.path = MotionPathKind::kLinear;
    if (held) {
      goal.maximum_tool0_x_axis_tilt_rad = kHeldProductMaximumUprightTiltRad;
    }
    if (escape && cycle.selection) {
      goal.grasp_escape = GraspEscape{
        cycle.grasp->poses.world_from_pregrasp_tool0,
        "restocker/object/" + std::to_string(cycle.selection->object_id.value),
        grasp_escape_links_};
    }
    return motion_verdict(run_motion(std::move(goal)));
  }

  [[nodiscard]] StepVerdict gripper_step(double target_m, double stall_band_m)
  {
    GripperGoal goal;
    goal.target_position_m = target_m;
    goal.stall_band_m = stall_band_m;
    const auto completion = run_gripper(goal);
    if (completion.outcome == GripperOutcome::kSucceeded) {
      return ok();
    }
    return fail(std::string(gripper_outcome_name(completion.outcome)) + ": " + completion.detail);
  }

  // CMB-126: the source product can be re-measured between the pre-grasp proof and the approach
  // (the station duty publishes its verdict twice and two proposals can disagree by ~22 mm). The
  // proven approach line then misses the product and the fingers hit it. Re-read the world state
  // immediately before the approach and, for a bounded move, rebuild the grasp and every leg
  // around the pose the planning scene now holds. The tray path keeps its exact original approach.
  [[nodiscard]] StepVerdict do_approach(Cycle & cycle)
  {
    if (cycle.surface == TurnReplaceSurface::kTray) {
      return motion_step(cycle, cycle.poses->grasp, "approach", false, true);
    }
    std::string detail;
    const auto snapshot = read_snapshot(detail);
    if (!snapshot) {
      return fail("approach pose refresh: " + detail);
    }
    const auto found = snapshot->objects.find(cycle.selection->object_id);
    if (found == snapshot->objects.end()) {
      return fail("approach pose refresh: the product is gone from the world state");
    }
    if (found->second.tracking_state != restocker_world_state::TrackingState::Tracked ||
      found->second.grasp_state != GraspState::Free)
    {
      return fail("approach pose refresh: the product is no longer free and tracked");
    }
    const Eigen::Isometry3d current = found->second.pose_in_world;
    const Eigen::Vector3d delta =
      current.translation() - cycle.object_pose_at_grasp.translation();
    if (!delta.allFinite()) {
      return fail("approach pose refresh: the product pose is not finite");
    }
    const double moved = delta.norm();
    if (moved <= kApproachPoseRefreshNoiseM) {
      return motion_step(cycle, cycle.poses->grasp, "approach", false, true);
    }
    if (moved > kApproachPoseRefreshToleranceM) {
      std::ostringstream out;
      out << "approach pose refresh: the product moved " << moved << " m since the grasp, beyond "
          << kApproachPoseRefreshToleranceM << " m";
      return fail(out.str());
    }
    TurnReplaceGeometryConfig refreshed_geometry = cycle.geometry;
    if (cycle.surface == TurnReplaceSurface::kInspectionStation &&
      !refreshed_geometry.carry_via_retract)
    {
      // A station turn is in place: if the product moved, its target moves with it, or the
      // refresh would reintroduce the lateral correction the turn avoids.
      refreshed_geometry.set_down_target_xy =
        Eigen::Vector2d(current.translation().x(), current.translation().y());
    }
    const auto poses = refresh_turn_replace_poses(
      cycle.grasp->poses.world_from_grasp_tool0, gripper_geometry_.tool0_from_grasp_center,
      delta, cycle.turn_rad, refreshed_geometry);
    if (!poses) {
      return fail("approach pose refresh: the refreshed legs could not be derived");
    }
    cycle.grasp->poses.world_from_grasp_tool0 = poses->grasp;
    cycle.grasp->poses.world_from_grasp_center =
      cycle.grasp->poses.world_from_grasp_tool0 * gripper_geometry_.tool0_from_grasp_center;
    cycle.grasp->poses.world_from_pregrasp_tool0.translation() += delta;
    cycle.grasp->poses.world_from_pregrasp_center.translation() += delta;
    cycle.geometry = refreshed_geometry;
    cycle.poses = *poses;
    cycle.object_pose_at_grasp = current;
    cycle.original_pose = pose_msg(current);
    RCLCPP_INFO(
      node_->get_logger(),
      "approach pose refreshed by (%.4f, %.4f, %.4f) m to the product's current pose",
      delta.x(), delta.y(), delta.z());
    return motion_step(cycle, cycle.poses->grasp, "approach", false, true);
  }

  [[nodiscard]] StepVerdict do_close(Cycle & cycle)
  {
    double stall = 0.0;
    if (grasp_.physical_hold) {
      stall = grasp_.hold_interference_per_side_m + kAttachmentJointToleranceM;
    }
    return gripper_step(cycle.grasp->hold_joint_position_m, stall);
  }

  [[nodiscard]] StepVerdict do_attach(Cycle & cycle)
  {
    std::string detail;
    const auto snapshot = read_snapshot(detail);
    if (!snapshot) {
      return fail(detail);
    }
    const auto found = snapshot->objects.find(cycle.selection->object_id);
    if (found == snapshot->objects.end()) {
      return fail("the product is gone from the world state");
    }
    AttachmentGoal goal;
    goal.direction = AttachmentDirection::kAttach;
    goal.scope = AttachmentScope::kFull;
    goal.object_id = cycle.selection->object_id.value;
    goal.reservation_token = cycle.reservation->token;
    goal.grasp_center_to_child =
      cycle.grasp->poses.world_from_grasp_center.inverse() * found->second.pose_in_world;
    for (std::size_t row = 0; row < 6; ++row) {
      for (std::size_t column = 0; column < 6; ++column) {
        goal.expected_pose_covariance[row * 6 + column] = found->second.pose_covariance(
          static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column));
      }
    }
    return attachment_verdict(run_attachment(goal), cycle, true);
  }

  [[nodiscard]] StepVerdict attachment_verdict(
    const AttachmentCompletion & completion, Cycle & cycle, bool attaching)
  {
    if (completion.outcome == AttachmentOutcome::kSucceeded) {
      (attaching ? cycle.attach_applied : cycle.detach_applied) = true;
      if (!attaching) {
        cycle.released_at = std::chrono::steady_clock::now();
        // A product actually dropped in the box is not observed and has no pose to watch for. A
        // discard cycle whose ladder returned it to the pad is a normal release: watch it.
        if (!cycle.discard_detach) {
          start_retrack_watch(cycle);
        }
      }
      return ok();
    }
    if (attachment_definitely_not_applied(completion.outcome)) {
      return fail(
        std::string(attachment_outcome_name(completion.outcome)) + ": " + completion.detail);
    }
    return StepVerdict{
      TurnReplaceEvent::kIndeterminate,
      std::string(attachment_outcome_name(completion.outcome)) + ": " + completion.detail};
  }

  [[nodiscard]] StepVerdict do_recheck(Cycle & cycle)
  {
    std::string detail;
    const auto snapshot = read_snapshot(detail);
    if (!snapshot) {
      return StepVerdict{TurnReplaceEvent::kFailed, detail};
    }
    cycle.snapshot = *snapshot;
    if (cycle.surface == TurnReplaceSurface::kTray) {
      cycle.spot = check_set_down(
        *cycle.poses, cycle.selection->product_envelope.radius_m,
        other_tray_products(*snapshot, cycle.selection->object_id, cycle.world_from_shelf),
        cycle.tray_bounds, cycle.geometry);
    } else {
      const std::vector<TrayFootprint> others =
        cycle.surface == TurnReplaceSurface::kInspectionStation ?
        all_other_products(*snapshot, cycle.selection->object_id) : std::vector<TrayFootprint>{};
      cycle.spot = check_target_surface(
        *cycle.poses, cycle.selection->product_envelope.radius_m, others, cycle.surface_bounds,
        cycle.geometry);
    }
    if (cycle.spot.verdict != SpotVerdict::kFree) {
      return StepVerdict{TurnReplaceEvent::kRefused, cycle.spot.detail};
    }
    return ok("target spot still free, margin " + std::to_string(cycle.spot.margin_m) + " m");
  }

  // The turn is a run of straight legs about the vertical axis through the grasp centre.
  [[nodiscard]] StepVerdict do_turn(Cycle & cycle)
  {
    const double total_deg = std::abs(static_cast<double>(cycle.goal.turn_deg));
    const std::size_t legs = total_deg < 1.0e-6 ? 0U :
      static_cast<std::size_t>(std::ceil(total_deg / kTurnLegDeg - 1.0e-9));
    for (std::size_t leg = cycle.turn_legs_done; leg < legs; ++leg) {
      const double fraction = static_cast<double>(leg + 1U) / static_cast<double>(legs);
      const auto poses = build_turn_replace_poses(
        cycle.grasp->poses.world_from_grasp_tool0, gripper_geometry_.tool0_from_grasp_center,
        cycle.turn_rad * fraction, cycle.geometry);
      if (!poses) {
        return fail("turn leg could not be derived");
      }
      const auto verdict = motion_step(
        cycle, poses->turned, "turn leg " + std::to_string(leg + 1U), true, false);
      if (verdict.event != TurnReplaceEvent::kSucceeded) {
        return verdict;
      }
      cycle.turn_legs_done = leg + 1U;
    }
    return ok();
  }

  [[nodiscard]] StepVerdict do_detach(Cycle & cycle, const TurnReplaceTransition & t)
  {
    AttachmentGoal goal;
    goal.direction = AttachmentDirection::kDetach;
    goal.scope = AttachmentScope::kFull;
    goal.object_id = cycle.selection->object_id.value;
    goal.reservation_token = cycle.reservation->token;
    // CMB-126: only a clean discard release at the box commits DISCARD, so world state removes
    // the object and reports it scrapped. A discard whose failure ladder returned the product to
    // the pad (or displaced it) must use the ordinary free release, or the object is marked
    // Removed while it physically stands on the pad. Every other surface is unchanged.
    cycle.discard_detach = t.discard_release;
    goal.detach_disposition = t.discard_release ?
      DetachDisposition::kDiscard : DetachDisposition::kReleaseWithoutMembership;
    return attachment_verdict(run_attachment(goal), cycle, false);
  }

  [[nodiscard]] StepVerdict do_release_reservation(Cycle & cycle, const TurnReplaceTransition & t)
  {
    if (!cycle.reservation) {
      return ok("no reservation");
    }
    // The stage decides which terminal the world state accepts. Never attached: the reservation
    // is canceled. Attached and released: a completed cycle ends clean, anything else ends as a
    // safe failure that leaves the world state in a recoverable fault for an operator.
    restocker_world_state::ReservationOutcome outcome;
    restocker_world_state::TaskPhase phase = restocker_world_state::TaskPhase::Idle;
    restocker_world_state::FaultState fault = restocker_world_state::FaultState::None;
    // CMB-117B: a failure whose ladder brought the product fully back (nothing held, not displaced) is a free release
    // that may end Succeeded, so one returned cycle no longer leaves the robot in a fault that blocks the campaign
    // (pilot 3); a displaced or held product keeps the fault, and Canceled stays for a cycle that never attached.
    const ReleaseKind kind = release_kind_for(
      t.pending_result, cycle.attach_applied, t.product_displaced, t.object_held);
    const bool returned_clean = kind == ReleaseKind::kSucceeded &&
      t.pending_result == TurnReplaceResult::kReturnedToOriginal;
    if (kind == ReleaseKind::kCanceled) {
      outcome = restocker_world_state::ReservationOutcome::Canceled;
    } else if (kind == ReleaseKind::kSucceeded) {
      outcome = restocker_world_state::ReservationOutcome::Succeeded;
    } else {
      outcome = restocker_world_state::ReservationOutcome::FailedSafe;
      phase = restocker_world_state::TaskPhase::Fault;
      fault = restocker_world_state::FaultState::Recoverable;
    }
    // The capability carries the reservation as the reserve reply described it. The release is
    // judged against the stage the world state holds now (Detached after the semantic detach),
    // so take the current record from a fresh snapshot, keeping only the token.
    std::string detail;
    const auto fresh = read_snapshot(detail);
    if (!fresh || !fresh->active_reservation ||
      fresh->active_reservation->reservation_id != cycle.reservation->reservation.reservation_id)
    {
      return fail("the active reservation could not be read back: " + detail);
    }
    cycle.reservation->reservation = *fresh->active_reservation;
    cycle.reservation->world_revision = fresh->revision;
    auto request = make_release_task_reservation_request(
      *cycle.reservation, "turn-replace-release-" + std::to_string(goal_generation_), outcome, phase,
      fault);
    if (!request) {
      return fail("release request: " + to_string(request.error().code));
    }
    auto shared_request =
      std::make_shared<WorldStateAsyncPort::ReleaseReservation::Request>(request.value());
    auto promise = std::make_shared<std::promise<
        AsyncServiceCompletion<WorldStateAsyncPort::ReleaseReservation::Response>>>();
    auto future = promise->get_future();
    const auto sent = world_state_->release_reservation(
      next_correlation(), shared_request,
      [promise](AsyncServiceCompletion<WorldStateAsyncPort::ReleaseReservation::Response> c) {
        promise->set_value(std::move(c));
      });
    if (!sent) {
      return fail("release refused: " + sent.detail);
    }
    if (future.wait_for(5s) != std::future_status::ready) {
      (void)world_state_->remove_pending_request(*sent.handle);
      return fail("release timed out");
    }
    const auto completion = future.get();
    if (!completion.has_response()) {
      return fail("release transport: " + completion.transport_error);
    }
    const auto ack = validate_release_task_reservation_response(*cycle.reservation, *completion.response);
    if (!ack) {
      return fail("release refused by the world state: " + ack.error().detail);
    }
    cycle.reservation.reset();
    if (returned_clean) {
      // The product is back at its place and the reservation no longer holds its pose: give the world state the
      // window of a re-track to see it there again, and say so. The outcome does not depend on it.
      const auto until = std::chrono::steady_clock::now() + retrack_timeout_;
      while (cycle.first_seen_s.load() < 0.0 && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(50ms);
      }
      if (cycle.first_seen_s.load() >= 0.0) {
        cycle.retrack_latency_s = cycle.first_seen_s.load();
        return ok("reservation released as a fully returned cycle; the product was re-tracked at its place " +
               std::to_string(cycle.retrack_latency_s) + " s after the detach");
      }
      return ok("reservation released as a fully returned cycle; the product was not re-observed at its place yet");
    }
    return ok("reservation released");
  }

  // The clock of the re-track latency starts at the physical detach and the watch starts with it,
  // so the retreat and the reservation release no longer hide when the world state caught up.
  void start_retrack_watch(Cycle & cycle)
  {
    if (!cycle.poses || !cycle.selection || cycle.watcher.joinable()) {
      return;
    }
    const rclcpp::Time detached_at = node_->now();
    const auto started = cycle.released_at;
    cycle.watcher = std::thread([this, &cycle, detached_at, started]() {
      while (!cycle.stop_watch.load() && cycle.first_seen_s.load() < 0.0 &&
      std::chrono::steady_clock::now() - started < 30s)
      {
        std::string detail;
        const auto snapshot = read_snapshot(detail);
        if (snapshot) {
          const auto found = snapshot->objects.find(cycle.selection->object_id);
          if (found != snapshot->objects.end()) {
            const auto & object = found->second;
            const double error =
            (object.pose_in_world.translation().head<2>() - cycle.watch_xy).norm();
            if (object.grasp_state == GraspState::Free &&
            object.tracking_state == restocker_world_state::TrackingState::Tracked &&
            object.observation_time >= detached_at && error <= retrack_tolerance_m_)
            {
              {
                std::lock_guard lock(cycle.watch_mutex);
                cycle.watched_pose = pose_msg(object.pose_in_world);
              }
              cycle.first_seen_s.store(
                std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
              return;
            }
          }
        }
        std::this_thread::sleep_for(100ms);
      }
    });
  }

  void stop_retrack_watch(Cycle & cycle)
  {
    cycle.stop_watch.store(true);
    if (cycle.watcher.joinable()) {
      cycle.watcher.join();
    }
  }

  [[nodiscard]] StepVerdict do_await_retrack(Cycle & cycle)
  {
    if (cycle.watcher.joinable()) {
      // Give the watch the window of this wait, then read what it found.
      const auto until = std::chrono::steady_clock::now() + retrack_timeout_;
      while (cycle.first_seen_s.load() < 0.0 && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(50ms);
      }
      stop_retrack_watch(cycle);
      if (cycle.first_seen_s.load() >= 0.0) {
        cycle.retrack_latency_s = cycle.first_seen_s.load();
        {
          std::lock_guard lock(cycle.watch_mutex);
          cycle.final_pose = cycle.watched_pose;
        }
        return ok("first observation at the target " + std::to_string(cycle.retrack_latency_s) +
               " s after the detach");
      }
      return fail("the product was not observed at the target");
    }
    const auto deadline = std::chrono::steady_clock::now() + retrack_timeout_;
    const auto started = cycle.released_at;
    std::string last_detail = "no snapshot";
    while (std::chrono::steady_clock::now() < deadline) {
      std::string detail;
      const auto snapshot = read_snapshot(detail);
      if (snapshot) {
        const auto found = snapshot->objects.find(cycle.selection->object_id);
        if (found != snapshot->objects.end()) {
          const auto & object = found->second;
          const double error =
            (object.pose_in_world.translation().head<2>() - cycle.poses->target_xy).norm();
          const bool fresh = object.grasp_state == GraspState::Free &&
            object.tracking_state == restocker_world_state::TrackingState::Tracked;
          last_detail = "tracked " + std::to_string(error) + " m from the target";
          if (fresh && error <= retrack_tolerance_m_) {
            cycle.final_pose = pose_msg(object.pose_in_world);
            cycle.retrack_latency_s = std::chrono::duration<double>(
              std::chrono::steady_clock::now() - started).count();
            return ok(last_detail);
          }
        }
      } else {
        last_detail = detail;
      }
      std::this_thread::sleep_for(200ms);
    }
    return fail(last_detail);
  }

  rclcpp::Node::SharedPtr node_;
  std::string planning_frame_;
  std::string workcell_root_frame_;
  bool require_scene_authority_{true};
  std::unique_ptr<ProductCollisionCatalog> catalog_;
  struct DeclaredProduct
  {
    std::string source_object_id;
    Eigen::Vector3d position;
    double radius_m;
  };
  std::vector<DeclaredProduct> declared_products_;
  WorkcellManipulationGeometry workcell_;
  GripperStagingGeometry gripper_geometry_;
  SelectionConfig selection_;
  GraspGenerationConfig grasp_;
  TurnReplaceGeometryConfig geometry_;
  StagingConfig staging_;
  double closed_hand_margin_m_{kClosedHandMarginM};
  double pregrasp_margin_m_{0.005};
  std::chrono::milliseconds planning_time_{20000};
  std::chrono::milliseconds segment_wait_{240000};
  std::chrono::milliseconds retrack_timeout_{5000};
  double neighbour_max_age_s_{90.0};
  double retrack_tolerance_m_{0.015};
  double station_unknown_source_radius_m_{0.0};
  double station_unknown_source_height_m_{0.0};
  std::vector<std::string> grasp_escape_links_;
  WorldStateServiceNames service_names_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::CallbackGroup::SharedPtr completion_group_;
  std::unique_ptr<WorldStateAsyncPort> world_state_;
  std::unique_ptr<MoveItMotionPort> motion_;
  std::unique_ptr<RosGripperPort> gripper_;
  std::unique_ptr<RosAttachmentPort> attachment_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::thread worker_;
  std::atomic<bool> busy_{false};
  std::atomic<bool> cancel_requested_{false};
  std::mutex correlation_mutex_;
  GoalGeneration goal_generation_{0};
  OperationGeneration operation_generation_{0};
};

}  // namespace
}  // namespace restocker_task_executor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  int status = 0;
  try {
    auto server = std::make_shared<restocker_task_executor::TurnReplaceNode>(options);
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(server->node());
    executor.spin();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("turn_replace"), "turn_replace node failed: %s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
