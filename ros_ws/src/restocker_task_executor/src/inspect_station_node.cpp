// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

// The CMB-126 inspection-station cycle: place on the fixed pad with one turn-and-replace goal,
// then turn in bounded steps between identity looks, and optionally discard after a full sweep.
// See inspect_station_node.hpp for the contract; this file is the wiring.

#include "restocker_task_executor/inspect_station_node.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>

#include <shape_msgs/msg/solid_primitive.hpp>
#include <restocker_interfaces/msg/tracked_object.hpp>

#include "restocker_task_executor/scene_geometry.hpp"

namespace restocker_task_executor
{
namespace
{

using TurnReplace = restocker_interfaces::action::TurnReplaceProduct;
using InspectResult = restocker_interfaces::action::InspectOnStation::Result;

// The one place the pure ledger's outcome set is turned into the action's wire constants. The
// ledger's own table test pins this mapping without ROS; the node must not invent a second one.
[[nodiscard]] constexpr std::uint8_t inspect_result_code(
  const inspect_station::FinalOutcome outcome) noexcept
{
  switch (outcome) {
    case inspect_station::FinalOutcome::kMatch: return InspectResult::OUTCOME_MATCH;
    case inspect_station::FinalOutcome::kExhausted: return InspectResult::OUTCOME_EXHAUSTED;
    case inspect_station::FinalOutcome::kDiscarded: return InspectResult::OUTCOME_DISCARDED;
    case inspect_station::FinalOutcome::kAborted:
    default:
      return InspectResult::OUTCOME_ABORTED;
  }
}

[[nodiscard]] const char * observation_verdict_name(
  const inspect_station::ObservationVerdict verdict)
{
  switch (verdict) {
    case inspect_station::ObservationVerdict::kIdentified: return "identified";
    case inspect_station::ObservationVerdict::kPending: return "pending";
    case inspect_station::ObservationVerdict::kUnresolved: return "unresolved";
    default: return "unknown";
  }
}

}  // namespace

InspectStationNode::InspectStationNode(const rclcpp::NodeOptions & options)
: node_(std::make_shared<rclcpp::Node>("inspect_station", options))
{
  planning_frame_ = declare("planning_frame", std::string("world"));
  const std::string action_name = declare("action_name", std::string("inspect_on_station"));
  turn_action_name_ =
    declare("turn_replace_action", std::string("/turn_replace_product"));
  viewpoint_action_name_ =
    declare("survey_viewpoint_action_name", std::string("/survey_viewpoint"));
  observation_topic_ =
    declare("observations_topic", std::string("/perception/object_observations"));
  station_target_topic_ =
    declare("station_confirm_target_topic", std::string("/perception/station_confirm_target"));
  world_state_service_name_ =
    declare("world_state_service_name", std::string("/world_state/get_snapshot"));
  station_refresh_topic_ =
    declare("refresh_look_topic", std::string("/inspect_station/refresh_look"));
  if (action_name.empty() || turn_action_name_.empty() || viewpoint_action_name_.empty() ||
    observation_topic_.empty() || station_target_topic_.empty() || planning_frame_.empty() ||
    world_state_service_name_.empty() || station_refresh_topic_.empty())
  {
    throw std::invalid_argument("inspect station action and topic names must not be empty");
  }

  const auto pad = declare(
    "station_pad_center_xyz_m", std::vector<double>{-1.10, -0.80, 0.75});
  if (pad.size() != 3U) {
    throw std::invalid_argument("station_pad_center_xyz_m must carry three values");
  }
  pad_x_m_ = pad[0];
  pad_y_m_ = pad[1];
  pad_surface_z_m_ = pad[2];
  fallback_product_half_height_m_ = declare("station_product_half_height_m", 0.145);
  product_catalog_path_ = declare("product_catalog_path", std::string());
  if (!product_catalog_path_.empty()) {
    auto catalog = ProductCollisionCatalog::load(product_catalog_path_);
    if (!catalog) {
      throw std::invalid_argument(
              "invalid product catalog: " + catalog.error().detail);
    }
    product_catalog_ =
      std::make_unique<ProductCollisionCatalog>(std::move(catalog.value()));
  }
  confirm_claim_radius_m_ = declare("confirm_claim_radius_m", 0.05);
  look_timeout_ = std::chrono::milliseconds(declare("look_timeout_ms", 120000));
  view_settle_ = std::chrono::milliseconds(declare("view_settle_ms", 400));
  turn_server_wait_ = std::chrono::milliseconds(declare("turn_server_wait_ms", 2000));
  observation_poll_ = std::chrono::milliseconds(declare("observation_poll_ms", 100));
  max_turn_retries_ = static_cast<std::uint32_t>(declare(
      "max_turn_retries", static_cast<std::int64_t>(1)));
  max_place_retries_ = static_cast<std::uint32_t>(declare(
      "max_place_retries", static_cast<std::int64_t>(1)));
  max_view_retries_ = static_cast<std::uint32_t>(declare(
      "max_view_retries", static_cast<std::int64_t>(1)));
  if (!(fallback_product_half_height_m_ >= 0.0) || !(confirm_claim_radius_m_ > 0.0) ||
    look_timeout_.count() <= 0 || view_settle_.count() < 0 ||
    turn_server_wait_.count() < 0 || observation_poll_.count() <= 0 ||
    max_turn_retries_ > 1U || max_place_retries_ > 1U || max_view_retries_ > 1U)
  {
    throw std::invalid_argument("inspect station look parameters are invalid");
  }

  inspect_station::StepLedgerConfig ledger;
  ledger.maximum_steps = static_cast<std::uint32_t>(declare(
      "maximum_steps", static_cast<std::int64_t>(inspect_station::kMaximumSteps)));
  ledger.maximum_accumulated_turn_deg =
    declare("maximum_accumulated_turn_deg", inspect_station::kMaximumAccumulatedTurnDeg);
  ledger.maximum_turn_per_step_deg =
    declare("maximum_turn_per_step_deg", inspect_station::kMaximumTurnPerStepDeg);
  ledger.default_direction = static_cast<int>(declare(
      "sweep_default_direction", static_cast<std::int64_t>(1)));
  if (ledger.maximum_steps == 0U || !(ledger.maximum_accumulated_turn_deg > 0.0) ||
    !(ledger.maximum_turn_per_step_deg > 0.0) ||
    !(ledger.maximum_turn_per_step_deg <= 45.0) ||
    (ledger.default_direction != 1 && ledger.default_direction != -1))
  {
    throw std::invalid_argument("inspect station step bounds are invalid");
  }
  ledger_config_ = ledger;

  // The station target's expect_within_m is the identity duty's look budget, not a distance: the
  // whole sweep's budget is announced on every step (tray/station.py). The pilot's prime tray look
  // and every station look share one ladder object_key, so the budget must also cover the look
  // that selected the product: maximum_steps + 2 (10 for the shipped eight steps), never 8.
  confirm_look_budget_ = declare(
    "confirm_look_budget", static_cast<double>(ledger.maximum_steps) + 2.0);
  if (!(confirm_look_budget_ >= 1.0)) {
    throw std::invalid_argument("confirm_look_budget must be at least one look");
  }

  // The pilot's direct pad confirm pose: 0.30 m standoff at 36 degrees above the pad, on the robot
  // side, boresight at the product centre. No tray framing solver and no fixed 0.09x0.09x0.29
  // box: the target carries the product's own catalogue height.
  confirm_standoff_m_ = declare("confirm_standoff_m", 0.30);
  confirm_tall_standoff_m_ = declare("confirm_tall_standoff_m", 0.38);
  confirm_tall_height_m_ = declare("confirm_tall_height_m", 0.21);
  confirm_elevation_deg_ = declare("confirm_elevation_deg", 36.0);
  turn_stance_standoff_m_ = declare("turn_stance_standoff_m", 0.30);
  turn_stance_elevation_deg_ = declare("turn_stance_elevation_deg", 36.0);
  confirm_position_tolerance_m_ = declare("confirm_position_tolerance_m", 0.0);
  confirm_orientation_tolerance_rad_ = declare("confirm_orientation_tolerance_rad", 0.0);
  viewpoint_server_wait_ = std::chrono::milliseconds(declare("viewpoint_server_wait_ms", 2000));
  // The post-place gate: the world state must hold the product tracked, free, within 8 cm of the
  // pad in x/y, and settled for 3 s before a look (the pilot driver's own gate).
  pad_pose_tolerance_m_ = declare("pad_pose_tolerance_m", 0.08);
  pad_z_tolerance_m_ = declare("pad_z_tolerance_m", 0.02);
  pad_settle_move_m_ = declare("pad_settle_move_m", 0.002);
  pad_settle_ = std::chrono::milliseconds(
    static_cast<std::int64_t>(declare("pad_settle_s", 3.0) * 1000.0));
  pad_gate_timeout_ = std::chrono::milliseconds(
    static_cast<std::int64_t>(declare("pad_gate_timeout_s", 10.0) * 1000.0));
  snapshot_timeout_ = std::chrono::milliseconds(
    static_cast<std::int64_t>(declare("snapshot_timeout_s", 2.0) * 1000.0));
  if (!(confirm_standoff_m_ > 0.0) || !(confirm_tall_standoff_m_ >= confirm_standoff_m_) ||
    !(confirm_tall_height_m_ > 0.0) ||
    !(confirm_elevation_deg_ > 0.0) || !(confirm_elevation_deg_ < 90.0) ||
    !(turn_stance_standoff_m_ > 0.0) || !(turn_stance_elevation_deg_ > 0.0) ||
    !(turn_stance_elevation_deg_ < 90.0) || !(confirm_position_tolerance_m_ >= 0.0) ||
    !(confirm_orientation_tolerance_rad_ >= 0.0) || viewpoint_server_wait_.count() < 0 ||
    !(pad_pose_tolerance_m_ > 0.0) || !(pad_z_tolerance_m_ > 0.0) ||
    !(pad_settle_move_m_ >= 0.0) ||
    pad_settle_.count() <= 0 || pad_gate_timeout_.count() < pad_settle_.count() ||
    snapshot_timeout_.count() <= 0)
  {
    throw std::invalid_argument("inspect station confirm-viewpoint parameters are invalid");
  }

  viewpoint_client_ =
    rclcpp_action::create_client<SurveyViewpoint>(node_, viewpoint_action_name_);
  world_state_client_ =
    node_->create_client<GetWorldState>(world_state_service_name_);

  station_target_publisher_ =
    node_->create_publisher<restocker_interfaces::msg::TrayProductReplaced>(
    station_target_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
  observation_subscription_ = node_->create_subscription<Observation>(
    observation_topic_, rclcpp::QoS(rclcpp::KeepLast(50)).reliable(),
    [this](Observation::ConstSharedPtr message) {
      std::scoped_lock lock(mutex_);
      observations_.push_back(StampedObservation{node_->now(), *message});
      constexpr std::size_t kMaximumBuffered = 2000U;
      if (observations_.size() > kMaximumBuffered) {
        observations_.erase(
          observations_.begin(),
          observations_.begin() + static_cast<std::ptrdiff_t>(observations_.size() / 2U));
      }
    });
  refresh_subscription_ =
    node_->create_subscription<restocker_interfaces::msg::TrayProductReplaced>(
    station_refresh_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
    [this](restocker_interfaces::msg::TrayProductReplaced::ConstSharedPtr message) {
      on_refresh_request(message);
    });
  turn_client_ = rclcpp_action::create_client<TurnReplace>(node_, turn_action_name_);

  server_ = rclcpp_action::create_server<InspectOnStation>(
    node_, action_name,
    [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const InspectOnStation::Goal> goal) {
      return handle_goal(*goal);
    },
    [this](const std::shared_ptr<InspectGoalHandle> &) {
      request_stop(true);
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [this](const std::shared_ptr<InspectGoalHandle> & handle) {start(handle);});

  RCLCPP_INFO(
    node_->get_logger(),
    "inspect station server ready on /%s: turns through %s, confirm legs through %s, looks on %s "
    "from %s",
    action_name.c_str(), turn_action_name_.c_str(), viewpoint_action_name_.c_str(),
    station_target_topic_.c_str(), observation_topic_.c_str());
}

InspectStationNode::~InspectStationNode()
{
  {
    std::scoped_lock lock(mutex_);
    shutdown_ = true;
  }
  if (worker_.joinable()) {
    worker_.join();
  }
  if (refresh_worker_.joinable()) {
    refresh_worker_.join();
  }
  terminate_outstanding_goal();
}

bool InspectStationNode::stop_requested() const
{
  std::scoped_lock lock(mutex_);
  return cancel_requested_ || shutdown_;
}

bool InspectStationNode::shutdown_requested() const
{
  std::scoped_lock lock(mutex_);
  return shutdown_;
}

void InspectStationNode::request_stop(const bool canceling)
{
  {
    std::scoped_lock lock(mutex_);
    if (canceling) {
      cancel_requested_ = true;
    } else {
      shutdown_ = true;
    }
  }
}

rclcpp_action::GoalResponse InspectStationNode::handle_goal(const InspectOnStation::Goal & goal)
{
  if (goal.source_object_id.empty()) {
    // The action resolves a product by source id or world-state id, but the station look can only
    // name the source handle: the identity duty and the replaced announcement both key on it.
    RCLCPP_WARN(
      node_->get_logger(),
      "rejecting an inspection with no source object id (the station look needs the handle)");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal.anchor_lane_id.empty()) {
    RCLCPP_WARN(node_->get_logger(), "rejecting an inspection with no anchor lane");
    return rclcpp_action::GoalResponse::REJECT;
  }
  std::scoped_lock lock(mutex_);
  if (busy_) {
    RCLCPP_WARN(node_->get_logger(), "rejecting an inspection while another is outstanding");
    return rclcpp_action::GoalResponse::REJECT;
  }
  busy_ = true;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void InspectStationNode::start(const std::shared_ptr<InspectGoalHandle> & handle)
{
  {
    std::scoped_lock lock(mutex_);
    outstanding_ = handle;
    cancel_requested_ = false;
  }
  if (worker_.joinable()) {
    worker_.join();
  }
  if (refresh_worker_.joinable()) {
    refresh_worker_.join();
  }
  worker_ = std::thread([this, handle] {run(handle);});
}

void InspectStationNode::run(const std::shared_ptr<InspectGoalHandle> & handle)
{
  auto result = std::make_shared<InspectOnStation::Result>();
  const InspectOnStation::Goal goal = *handle->get_goal();
  try {
    execute(handle, goal, *result);
  } catch (const std::exception & error) {
    result->outcome = InspectOnStation::Result::OUTCOME_ABORTED;
    result->detail = std::string("inspection failed: ") + error.what();
    RCLCPP_ERROR(node_->get_logger(), "%s", result->detail.c_str());
  }
  bool canceled = false;
  {
    std::scoped_lock lock(mutex_);
    canceled = cancel_requested_;
  }
  finish(handle, result, canceled);
}

void InspectStationNode::execute(
  const std::shared_ptr<InspectGoalHandle> & handle, const InspectOnStation::Goal & goal,
  InspectOnStation::Result & result)
{
  result.outcome = InspectOnStation::Result::OUTCOME_UNSET;
  result.detail.clear();
  result.sku.clear();
  result.steps = 0U;
  result.accumulated_turn_deg = 0.0F;
  result.pending_views = 0U;
  {
    std::scoped_lock lock(mutex_);
    last_match_.reset();
  }

  if (goal.source_object_id.empty()) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kAbort, false));
    result.detail = "the goal names no source object id (the station look needs the handle)";
    return;
  }
  if (goal.anchor_lane_id.empty()) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kAbort, false));
    result.detail = "the goal names no anchor lane for the reservation";
    return;
  }
  if (!turn_client_ || !turn_client_->wait_for_action_server(turn_server_wait_)) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kAbort, false));
    result.detail = "the turn-and-replace action server was not available";
    return;
  }

  inspect_station::StepLedger ledger(ledger_config_);
  const auto record_progress = [&]() {
      result.steps = ledger.steps();
      result.accumulated_turn_deg = static_cast<float>(ledger.accumulated_turn_deg());
      result.pending_views = ledger.pending_views();
    };
  const auto stop_aborted = [&](std::string detail) {
      result.outcome = inspect_result_code(
        inspect_station::resolve_outcome(inspect_station::LedgerAction::kAbort, false));
      result.detail = std::move(detail);
      record_progress();
      cancel_station_target(goal.source_object_id);
    };

  // Where the product stood before the first placement, and its class/SKU for the look target's
  // height: both come from the latest observation of the same handle. The station target carries
  // the origin so the learned duty's placed-pose hint fires (it does nothing when origin and
  // placed coincide). When no observation is buffered, the pad itself suppresses the hint and the
  // fallback half height is used.
  double origin_x = pad_x_m_;
  double origin_y = pad_y_m_;
  std::optional<Observation> reference_observation;
  {
    std::scoped_lock lock(mutex_);
    bool found = false;
    rclcpp::Time newest;
    for (const StampedObservation & entry : observations_) {
      if (entry.observation.source_object_id != goal.source_object_id ||
        entry.observation.status != Observation::STATUS_OK)
      {
        continue;
      }
      if (!found || entry.received >= newest) {
        origin_x = entry.observation.pose.pose.position.x;
        origin_y = entry.observation.pose.pose.position.y;
        newest = entry.received;
        reference_observation = entry.observation;
        found = true;
      }
    }
  }
  const double half_height = reference_observation ?
    product_half_height_m(*reference_observation) : fallback_product_half_height_m_;

  // Place (turn 0) on the station.
  TurnCycle placed = run_turn_cycle(
    goal.source_object_id, goal.anchor_lane_id, 0.0,
    TurnReplace::Goal::SURFACE_INSPECTION_STATION);
  if (placed.stopped_by_cancel || stop_requested()) {
    stop_aborted("inspection canceled while placing the product");
    return;
  }
  if (placed.unavailable) {
    stop_aborted(placed.detail);
    return;
  }
  if (!good_station_cycle(placed)) {
    stop_aborted(
      placed.reservation_active ?
      "placing on the station left an active reservation (stranded): " + placed.detail :
      "placing on the station did not finish cleanly (outcome " +
      std::to_string(static_cast<unsigned>(placed.outcome)) + "): " + placed.detail);
    return;
  }

  double first_look_x = placed.has_set_down ? placed.set_down_x : pad_x_m_;
  double first_look_y = placed.has_set_down ? placed.set_down_y : pad_y_m_;

  // B12/B15/B16: a place that reported REPLACED_NOT_RETRACKED may still be sitting on the pad
  // with the world state elsewhere. Prepare a station look (confirm view arrival, settle, then
  // target announce) and gate the pad *before* any look. The target is never published from the
  // carry/retreat stance. If the gate still fails, retry the place once; a view/settle failure
  // aborts instead of retrying the place. This decision is independent of the later look.
  LookResult look_result;
  std::int64_t announced_ns = 0;
  if (placed.outcome == TurnReplace::Result::OUTCOME_REPLACED_NOT_RETRACKED) {
    bool prepared = prepare_station_look(
      goal.source_object_id, first_look_x, first_look_y, origin_x, origin_y, half_height,
      look_result, announced_ns);
    std::uint32_t place_retries = 0U;
    while (!prepared && look_result.pad_gate_failed &&
      inspect_station::place_retry_allowed(
        true, true, placed.object_held, placed.reservation_active, place_retries,
        max_place_retries_))
    {
      ++place_retries;
      RCLCPP_WARN(
        node_->get_logger(),
        "place ended replaced_not_retracked and the world state did not put the product on the "
        "pad; retrying the place once (%u/%u) before aborting", place_retries,
        max_place_retries_);
      placed = run_turn_cycle(
        goal.source_object_id, goal.anchor_lane_id, 0.0,
        TurnReplace::Goal::SURFACE_INSPECTION_STATION);
      if (placed.stopped_by_cancel || stop_requested()) {
        stop_aborted("inspection canceled while retrying the place");
        return;
      }
      if (placed.unavailable) {
        stop_aborted(placed.detail);
        return;
      }
      if (!good_station_cycle(placed)) {
        stop_aborted(
          placed.reservation_active ?
          "the place retry left an active reservation (stranded): " + placed.detail :
          "the place retry did not finish cleanly (outcome " +
          std::to_string(static_cast<unsigned>(placed.outcome)) + "): " + placed.detail);
        return;
      }
      first_look_x = placed.has_set_down ? placed.set_down_x : pad_x_m_;
      first_look_y = placed.has_set_down ? placed.set_down_y : pad_y_m_;
      prepared = prepare_station_look(
        goal.source_object_id, first_look_x, first_look_y, origin_x, origin_y, half_height,
        look_result, announced_ns);
    }
    if (!prepared) {
      stop_aborted(look_result.detail);
      return;
    }
    look_result = look(goal.source_object_id, announced_ns, look_timeout_);
  } else {
    look_result = station_look(
      goal.source_object_id, first_look_x, first_look_y, origin_x, origin_y, half_height);
  }
  if (look_result.aborted) {
    stop_aborted(look_result.detail);
    return;
  }
  inspect_station::LedgerAction action = ledger.record(look_result.verdict);
  RCLCPP_INFO(
    node_->get_logger(), "station look before any turn: %s (%s)",
    observation_verdict_name(look_result.verdict), look_result.detail.c_str());
  if (action == inspect_station::LedgerAction::kMatch) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kMatch, false));
    result.sku = look_result.sku;
    result.detail = "the product was named on the station: " + look_result.detail;
    remember_match(MatchContext{
      goal.source_object_id, first_look_x, first_look_y, origin_x, origin_y, half_height});
    record_progress();
    cancel_station_target(goal.source_object_id);
    return;
  }
  if (action == inspect_station::LedgerAction::kExhausted) {
    record_progress();
    finish_no_match(
      goal.source_object_id, goal.anchor_lane_id, goal.discard_if_unmatched, result);
    return;
  }

  while (true) {
    if (stop_requested()) {
      stop_aborted("inspection canceled between station steps");
      return;
    }
    const std::optional<double> turn =
      ledger.next_turn_deg(look_result.relook_azimuth_delta_deg);
    if (!turn) {
      record_progress();
      finish_no_match(
        goal.source_object_id, goal.anchor_lane_id, goal.discard_if_unmatched, result);
      return;
    }

    auto feedback = std::make_shared<InspectOnStation::Feedback>();
    feedback->state = "turning";
    feedback->step = ledger.steps() + 1U;
    feedback->accumulated_turn_deg = static_cast<float>(ledger.accumulated_turn_deg());
    try {
      handle->publish_feedback(feedback);
    } catch (...) {
    }

    RCLCPP_INFO(
      node_->get_logger(), "station step %u: turning the product by %.1f deg",
      ledger.steps() + 1U, *turn);
    // Decouple the turn stance from the look stance: the look may have used a farther framing
    // standoff, but the grasp needs the pilot's reachable 0.30 m / 36-degree stance. Command it
    // before every turn and every retry.
    std::string stance_detail;
    if (!move_to_confirm_view(
        goal.source_object_id, pad_x_m_, pad_y_m_, half_height, turn_stance_standoff_m_,
        turn_stance_elevation_deg_, "station turn stance", stance_detail))
    {
      stop_aborted("the station turn stance could not be commanded: " + stance_detail);
      return;
    }
    TurnCycle cycle = run_turn_cycle(
      goal.source_object_id, goal.anchor_lane_id, *turn,
      TurnReplace::Goal::SURFACE_INSPECTION_STATION);
    if (cycle.stopped_by_cancel || stop_requested()) {
      stop_aborted("inspection canceled while turning the product");
      return;
    }
    if (cycle.unavailable) {
      stop_aborted(cycle.detail);
      return;
    }
    const bool unchanged_failure =
      cycle.outcome == TurnReplace::Result::OUTCOME_REFUSED_UNCHANGED ||
      cycle.outcome == TurnReplace::Result::OUTCOME_FAILED_UNCHANGED;
    std::uint32_t turn_retries = 0U;
    while (!good_station_cycle(cycle) &&
      inspect_station::turn_retry_allowed(
        unchanged_failure, cycle.object_held, cycle.reservation_active, turn_retries,
        max_turn_retries_))
    {
      ++turn_retries;
      RCLCPP_WARN(
        node_->get_logger(),
        "station turn %.1f deg did not move the product (outcome %u); re-commanding the pad "
        "confirm view and retrying once (%u/%u)",
        *turn, static_cast<unsigned>(cycle.outcome), turn_retries, max_turn_retries_);
      std::string retreat_detail;
      if (!move_to_confirm_view(
          goal.source_object_id, pad_x_m_, pad_y_m_, half_height, turn_stance_standoff_m_,
          turn_stance_elevation_deg_, "station turn retry", retreat_detail))
      {
        stop_aborted(
          "a station turn left the product unchanged, and the retry retreat failed: " +
          retreat_detail);
        return;
      }
      cycle = run_turn_cycle(
        goal.source_object_id, goal.anchor_lane_id, *turn,
        TurnReplace::Goal::SURFACE_INSPECTION_STATION);
      if (cycle.stopped_by_cancel || stop_requested()) {
        stop_aborted("inspection canceled while retrying the station turn");
        return;
      }
      if (cycle.unavailable) {
        stop_aborted(cycle.detail);
        return;
      }
    }
    if (!good_station_cycle(cycle)) {
      stop_aborted(
        cycle.reservation_active ?
        "a station turn left an active reservation (stranded): " + cycle.detail :
        "a station turn did not finish cleanly (outcome " +
        std::to_string(static_cast<unsigned>(cycle.outcome)) + ") after " +
        std::to_string(turn_retries) + " retry(ies): " + cycle.detail);
      return;
    }
    ledger.note_turn(*turn);

    look_result = station_look(
      goal.source_object_id,
      cycle.has_set_down ? cycle.set_down_x : pad_x_m_,
      cycle.has_set_down ? cycle.set_down_y : pad_y_m_,
      origin_x, origin_y, half_height);
    if (look_result.aborted) {
      stop_aborted(look_result.detail);
      return;
    }
    action = ledger.record(look_result.verdict);
    RCLCPP_INFO(
      node_->get_logger(), "station step %u look: %s (%s)", ledger.steps(),
      observation_verdict_name(look_result.verdict), look_result.detail.c_str());
    if (action == inspect_station::LedgerAction::kMatch) {
      result.outcome = inspect_result_code(
        inspect_station::resolve_outcome(inspect_station::LedgerAction::kMatch, false));
      result.sku = look_result.sku;
      result.detail = "the product was named on the station after " +
        std::to_string(ledger.steps()) + " turn step(s): " + look_result.detail;
      remember_match(MatchContext{
        goal.source_object_id,
        cycle.has_set_down ? cycle.set_down_x : pad_x_m_,
        cycle.has_set_down ? cycle.set_down_y : pad_y_m_,
        origin_x, origin_y, half_height});
      record_progress();
      cancel_station_target(goal.source_object_id);
      return;
    }
    if (action == inspect_station::LedgerAction::kExhausted) {
      record_progress();
      finish_no_match(
        goal.source_object_id, goal.anchor_lane_id, goal.discard_if_unmatched, result);
      return;
    }
    auto looked = std::make_shared<InspectOnStation::Feedback>();
    looked->state = "looking";
    looked->step = ledger.steps();
    looked->accumulated_turn_deg = static_cast<float>(ledger.accumulated_turn_deg());
    try {
      handle->publish_feedback(looked);
    } catch (...) {
    }
  }
}

InspectStationNode::TurnCycle InspectStationNode::run_turn_cycle(
  const std::string & source_object_id, const std::string & anchor_lane_id, const double turn_deg,
  const std::uint8_t target_surface)
{
  using namespace std::chrono_literals;
  TurnCycle cycle;
  if (!turn_client_) {
    cycle.unavailable = true;
    cycle.detail = "the turn-and-replace action client is not configured";
    return cycle;
  }
  if (!turn_client_->wait_for_action_server(turn_server_wait_)) {
    cycle.unavailable = true;
    cycle.detail = "the turn-and-replace action server was not available";
    return cycle;
  }

  TurnReplace::Goal goal;
  goal.source_object_id = source_object_id;
  goal.anchor_lane_id = anchor_lane_id;
  goal.turn_deg = static_cast<float>(turn_deg);
  goal.forward_m = 0.0F;
  goal.target_surface = target_surface;

  // The cycle records where it set the product down; the station look is not announced here. A
  // look taken from the carry/release stance is not framed (LOOK-DIAGNOSIS.md), so it is only
  // announced after a real confirm-viewpoint leg has moved the camera.
  auto set_down_recorded = std::make_shared<std::atomic<bool>>(false);
  // 0 nothing yet, 1 descending, 2 the set-down descent finished (release follows it), -1 the
  // failure ladder took over.
  auto descended = std::make_shared<std::atomic<int>>(0);
  auto set_down_x = std::make_shared<std::atomic<double>>(pad_x_m_);
  auto set_down_y = std::make_shared<std::atomic<double>>(pad_y_m_);
  const double pad_x = pad_x_m_;
  const double pad_y = pad_y_m_;
  rclcpp_action::Client<TurnReplace>::SendGoalOptions options;
  options.feedback_callback =
    [descended, set_down_recorded, set_down_x, set_down_y, pad_x, pad_y](
    rclcpp_action::ClientGoalHandle<TurnReplace>::SharedPtr,
    const std::shared_ptr<const TurnReplace::Feedback> feedback) {
      if (!feedback) {
        return;
      }
      if (feedback->state == "descend") {
        descended->store(1);
      } else if (feedback->state == "release" && descended->load() == 1) {
        descended->store(2);
      } else if (feedback->state.rfind("return", 0) == 0) {
        descended->store(-1);
      }
      if (!set_down_recorded->load() && descended->load() == 2 &&
        (feedback->state == "detach" || feedback->state == "retreat" ||
        feedback->state == "await_retrack"))
      {
        set_down_recorded->store(true);
        set_down_x->store(feedback->has_target ? feedback->target_x : pad_x);
        set_down_y->store(feedback->has_target ? feedback->target_y : pad_y);
      }
    };

  auto send = turn_client_->async_send_goal(goal, options);
  while (send.wait_for(50ms) != std::future_status::ready) {
    if (shutdown_requested()) {
      cycle.stopped_by_cancel = true;
      return cycle;
    }
  }
  const TurnGoalHandle::SharedPtr handle = send.get();
  if (!handle) {
    cycle.unavailable = true;
    cycle.detail = "the turn-and-replace action server rejected the goal";
    return cycle;
  }

  auto result_future = turn_client_->async_get_result(handle);
  bool cancel_sent = false;
  while (result_future.wait_for(50ms) != std::future_status::ready) {
    if (stop_requested() && !cancel_sent) {
      cycle.stopped_by_cancel = true;
      (void)turn_client_->async_cancel_goal(handle);
      cancel_sent = true;
    }
    if (shutdown_requested()) {
      cycle.stopped_by_cancel = true;
      return cycle;
    }
  }
  const auto wrapped = result_future.get();
  cycle.has_set_down = set_down_recorded->load();
  cycle.set_down_x = set_down_x->load();
  cycle.set_down_y = set_down_y->load();
  if (wrapped.result) {
    cycle.outcome = wrapped.result->outcome;
    cycle.detail = wrapped.result->detail;
    cycle.object_held = wrapped.result->object_held;
    cycle.reservation_active = wrapped.result->reservation_active;
    cycle.scrapped = wrapped.result->scrapped;
    cycle.has_final_pose = wrapped.result->has_final_pose;
    cycle.final_pose = wrapped.result->final_pose;
  } else {
    // No delivered result: the product may be held and the arm's state is unknown. Fail closed.
    cycle.outcome = TurnReplace::Result::OUTCOME_HELD_OPERATOR_REQUIRED;
    cycle.object_held = true;
    cycle.detail = "the turn-and-replace goal ended without a result";
  }
  RCLCPP_INFO(
    node_->get_logger(),
    "turn-and-replace of '%s' on surface %u: outcome %u held=%d scrapped=%d - %s",
    source_object_id.c_str(), static_cast<unsigned>(target_surface),
    static_cast<unsigned>(cycle.outcome), static_cast<int>(cycle.object_held),
    static_cast<int>(cycle.scrapped), cycle.detail.c_str());
  return cycle;
}

void InspectStationNode::remember_match(const MatchContext & context)
{
  std::scoped_lock lock(mutex_);
  last_match_ = context;
}

void InspectStationNode::on_refresh_request(
  const restocker_interfaces::msg::TrayProductReplaced::ConstSharedPtr & message)
{
  if (!message || message->source_object_id.empty()) {
    return;
  }
  MatchContext context;
  {
    std::scoped_lock lock(mutex_);
    if (shutdown_ || !last_match_ ||
      last_match_->source_object_id != message->source_object_id)
    {
      return;
    }
    if (busy_) {
      RCLCPP_INFO(
        node_->get_logger(),
        "station refresh for '%s' ignored: the node is busy with another goal or refresh",
        message->source_object_id.c_str());
      return;
    }
    busy_ = true;
    context = *last_match_;
  }
  if (refresh_worker_.joinable()) {
    refresh_worker_.join();
  }
  refresh_worker_ = std::thread([this, context] {run_refresh(context);});
}

void InspectStationNode::run_refresh(const MatchContext & context)
{
  RCLCPP_INFO(
    node_->get_logger(),
    "station refresh: re-commanding the pad confirm viewpoint and re-observing '%s'",
    context.source_object_id.c_str());
  const LookResult refreshed = station_look(
    context.source_object_id, context.x, context.y, context.origin_x, context.origin_y,
    context.product_half_height_m);
  // B8: finalize the station target after the refresh (success or failure). The perception's
  // is_final path clears the target and calls settle_move, releasing the pad claim; otherwise a
  // claim survives the product's later lane placement and the next station attempt sees a ghost.
  cancel_station_target(context.source_object_id);
  if (refreshed.aborted) {
    RCLCPP_WARN(
      node_->get_logger(), "station refresh of '%s' failed: %s",
      context.source_object_id.c_str(), refreshed.detail.c_str());
  } else {
    RCLCPP_INFO(
      node_->get_logger(), "station refresh of '%s' published a fresh observation (%s)",
      context.source_object_id.c_str(), refreshed.detail.c_str());
  }
  std::scoped_lock lock(mutex_);
  busy_ = false;
}

double InspectStationNode::product_half_height_m(const Observation & observation) const
{
  if (!product_catalog_ || observation.product_class == Observation::PRODUCT_CLASS_UNKNOWN ||
    observation.product_class > Observation::PRODUCT_CLASS_CONTOUR_BOTTLE)
  {
    return fallback_product_half_height_m_;
  }
  std::optional<std::string> sku;
  if (observation.has_sku && !observation.sku.empty()) {
    sku = observation.sku;
  }
  const auto geometry = product_catalog_->resolve(
    static_cast<CatalogProductClass>(observation.product_class), sku);
  if (!geometry) {
    return fallback_product_half_height_m_;
  }
  const shape_msgs::msg::SolidPrimitive & primitive = geometry.value().primitive;
  if (primitive.type == shape_msgs::msg::SolidPrimitive::CYLINDER &&
    primitive.dimensions.size() > shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT)
  {
    const double height =
      primitive.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT];
    if (std::isfinite(height) && height > 0.0) {
      return height / 2.0;
    }
  }
  if (primitive.type == shape_msgs::msg::SolidPrimitive::BOX &&
    primitive.dimensions.size() > shape_msgs::msg::SolidPrimitive::BOX_Z)
  {
    const double height = primitive.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z];
    if (std::isfinite(height) && height > 0.0) {
      return height / 2.0;
    }
  }
  return fallback_product_half_height_m_;
}

bool InspectStationNode::run_viewpoint_leg(
  const inspect_station::PadConfirmPose & pose, const std::string & label,
  std::string & detail)
{
  using namespace std::chrono_literals;
  if (!viewpoint_client_ ||
    !viewpoint_client_->wait_for_action_server(viewpoint_server_wait_))
  {
    detail = "the survey viewpoint action server was not available for the station confirm leg";
    return false;
  }
  SurveyViewpoint::Goal leg;
  leg.camera_optical_pose.header.frame_id = planning_frame_;
  leg.camera_optical_pose.header.stamp = node_->now();
  leg.camera_optical_pose.pose.position.x = pose.eye_x;
  leg.camera_optical_pose.pose.position.y = pose.eye_y;
  leg.camera_optical_pose.pose.position.z = pose.eye_z;
  leg.camera_optical_pose.pose.orientation.x = pose.qx;
  leg.camera_optical_pose.pose.orientation.y = pose.qy;
  leg.camera_optical_pose.pose.orientation.z = pose.qz;
  leg.camera_optical_pose.pose.orientation.w = pose.qw;
  leg.label = label;
  leg.position_tolerance_m = confirm_position_tolerance_m_;
  leg.orientation_tolerance_rad = confirm_orientation_tolerance_rad_;

  auto send = viewpoint_client_->async_send_goal(leg);
  while (send.wait_for(50ms) != std::future_status::ready) {
    if (shutdown_requested()) {
      detail = "the station confirm leg was abandoned at shutdown";
      return false;
    }
  }
  const ViewpointGoalHandle::SharedPtr handle = send.get();
  if (!handle) {
    detail = "the survey viewpoint server rejected the station confirm leg";
    return false;
  }
  auto result_future = viewpoint_client_->async_get_result(handle);
  bool cancel_sent = false;
  while (result_future.wait_for(50ms) != std::future_status::ready) {
    if (stop_requested() && !cancel_sent) {
      (void)viewpoint_client_->async_cancel_goal(handle);
      cancel_sent = true;
    }
    if (shutdown_requested()) {
      detail = "the station confirm leg was abandoned at shutdown";
      return false;
    }
  }
  const auto wrapped = result_future.get();
  if (stop_requested()) {
    detail = "the inspection was canceled during the station confirm leg";
    return false;
  }
  if (!wrapped.result) {
    detail = "the station confirm leg ended without a result";
    return false;
  }
  if (wrapped.result->outcome != SurveyViewpoint::Result::OUTCOME_ARRIVED) {
    detail = "the station confirm leg did not arrive (outcome " +
      std::to_string(static_cast<unsigned>(wrapped.result->outcome)) + "): " +
      wrapped.result->detail;
    return false;
  }
  return true;
}

bool InspectStationNode::confirm_pad_world_state(
  const std::string & source_object_id, const double pad_x, const double pad_y,
  const double expected_z, std::string & detail)
{
  using namespace std::chrono_literals;
  if (!world_state_client_ || !world_state_client_->wait_for_service(snapshot_timeout_)) {
    detail = "the world-state snapshot service was unavailable";
    return false;
  }
  const auto deadline = std::chrono::steady_clock::now() + pad_gate_timeout_;
  std::optional<std::pair<double, double>> last_xy;
  std::optional<std::chrono::steady_clock::time_point> stable_since;
  std::string last_state = "not seen";
  while (!stop_requested()) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      break;
    }
    auto request = std::make_shared<GetWorldState::Request>();
    auto future = world_state_client_->async_send_request(request);
    const auto snapshot_deadline = now + snapshot_timeout_;
    while (future.wait_for(100ms) != std::future_status::ready) {
      if (stop_requested()) {
        detail = "the inspection was canceled while waiting for the world-state gate";
        return false;
      }
      if (std::chrono::steady_clock::now() >= snapshot_deadline) {
        detail = "the world-state snapshot did not answer";
        return false;
      }
    }
    const auto response = future.get();
    if (!response) {
      detail = "the world-state snapshot response was empty";
      return false;
    }
    const auto observed_at = std::chrono::steady_clock::now();
    const auto & objects = response->snapshot.objects;
    const auto found = std::find_if(
      objects.begin(), objects.end(), [&source_object_id](const auto & object) {
        return object.source_object_id == source_object_id;
      });
    if (found == objects.end()) {
      last_state = "the product is not in the snapshot";
      stable_since.reset();
      last_xy.reset();
    } else {
      const auto & object = *found;
      const double object_x = object.pose.pose.position.x;
      const double object_y = object.pose.pose.position.y;
      const double object_z = object.pose.pose.position.z;
      const double offset = std::hypot(object_x - pad_x, object_y - pad_y);
      const double height_error = object_z - expected_z;
      const bool tracked =
        object.tracking_state == restocker_interfaces::msg::TrackedObject::TRACKING_TRACKED;
      const bool free =
        object.grasp_state == restocker_interfaces::msg::TrackedObject::GRASP_FREE;
      const bool good = inspect_station::pad_pose_good(
        tracked, free, object_x, object_y, object_z, pad_x, pad_y, expected_z,
        pad_pose_tolerance_m_, pad_z_tolerance_m_);
      if (!good) {
        last_state = "tracking=" + std::to_string(object.tracking_state) +
          " grasp=" + std::to_string(object.grasp_state) + " xy offset=" +
          std::to_string(offset) + " m, z=" + std::to_string(object_z) +
          " (expected " + std::to_string(expected_z) + " +/- " +
          std::to_string(pad_z_tolerance_m_) + ", error " +
          std::to_string(height_error) + " m)";
        stable_since.reset();
        last_xy.reset();
      } else {
        const bool moved = last_xy && std::hypot(
          object_x - last_xy->first, object_y - last_xy->second) > pad_settle_move_m_;
        if (moved) {
          stable_since.reset();
        }
        last_xy = std::make_pair(object_x, object_y);
        if (!stable_since) {
          stable_since = observed_at;
        }
        if (observed_at - *stable_since >= pad_settle_) {
          detail = "the product is at the pad (xy offset " + std::to_string(offset) +
            " m, z " + std::to_string(object_z) + " m against " +
            std::to_string(expected_z) + " m) and settled";
          return true;
        }
        last_state = "at the pad (xy offset " + std::to_string(offset) +
          " m, z " + std::to_string(object_z) + " m), settling";
      }
    }
    std::this_thread::sleep_for(500ms);
  }
  detail = "the world state did not hold the product on the pad before the look (" +
    last_state + ")";
  return false;
}

bool InspectStationNode::move_to_confirm_view(
  const std::string & source_object_id, const double x, const double y,
  const double product_half_height_m, const double standoff_m, const double elevation_deg,
  const std::string & label, std::string & detail)
{
  constexpr double kPi = 3.14159265358979323846;
  const double product_height = 2.0 * product_half_height_m;
  const double target_z = pad_surface_z_m_ + product_half_height_m;
  const inspect_station::PadConfirmPose pose = inspect_station::direct_pad_confirm_pose(
    x, y, target_z, standoff_m, elevation_deg * kPi / 180.0);
  RCLCPP_INFO(
    node_->get_logger(),
    "%s for '%s' (height %.3f m): target (%.3f, %.3f, %.3f), eye (%.3f, %.3f, %.3f), "
    "q (%.6f, %.6f, %.6f, %.6f), %.2f m at %.1f deg",
    label.c_str(), source_object_id.c_str(), product_height, x, y, target_z, pose.eye_x,
    pose.eye_y, pose.eye_z, pose.qx, pose.qy, pose.qz, pose.qw, standoff_m, elevation_deg);
  const std::uint32_t attempts = max_view_retries_ + 1U;
  for (std::uint32_t attempt = 0U; attempt < attempts; ++attempt) {
    if (run_viewpoint_leg(pose, label, detail)) {
      return true;
    }
    if (attempt + 1U < attempts && !stop_requested()) {
      RCLCPP_WARN(
        node_->get_logger(),
        "%s for '%s' did not arrive (%s); retrying the view once (%u/%u)",
        label.c_str(), source_object_id.c_str(), detail.c_str(), attempt + 1U,
        max_view_retries_);
      continue;
    }
    break;
  }
  return false;
}

bool InspectStationNode::prepare_station_look(
  const std::string & source_object_id, const double x, const double y, const double origin_x,
  const double origin_y, const double product_half_height_m, LookResult & result,
  std::int64_t & announced_ns)
{
  std::string detail;
  const double look_standoff = inspect_station::pad_confirm_standoff_m(
    2.0 * product_half_height_m, confirm_standoff_m_, confirm_tall_standoff_m_,
    confirm_tall_height_m_);
  if (!move_to_confirm_view(
      source_object_id, x, y, product_half_height_m, look_standoff, confirm_elevation_deg_,
      "station confirm", detail))
  {
    result.aborted = true;
    result.detail = detail;
    return false;
  }
  // The view result is the action's arrival, but the camera/frame pipeline can still be settling.
  // Wait here, before any look target is announced, so perception never serves the look from the
  // carry/retreat stance (attempt 14's step-1 framing refusal).
  if (view_settle_.count() > 0) {
    const auto settle_deadline = node_->now() + rclcpp::Duration::from_nanoseconds(
      std::chrono::duration_cast<std::chrono::nanoseconds>(view_settle_).count());
    if (!sleep_until(settle_deadline)) {
      result.aborted = true;
      result.detail = "the inspection was canceled while the confirm view settled";
      return false;
    }
  }
  const double target_z = pad_surface_z_m_ + product_half_height_m;
  // Only now, with the camera arrived and settled, announce the station look. The announcement
  // also moves the learned duty's placed-pose hint to the pad, which the gate below waits on.
  announced_ns = node_->now().nanoseconds();
  publish_station_target(
    source_object_id, x, y, origin_x, origin_y, product_half_height_m);
  if (!confirm_pad_world_state(source_object_id, x, y, target_z, detail)) {
    result.aborted = true;
    result.pad_gate_failed = true;
    result.detail = detail;
    cancel_station_target(source_object_id);
    return false;
  }
  return true;
}

InspectStationNode::LookResult InspectStationNode::station_look(
  const std::string & source_object_id, const double x, const double y, const double origin_x,
  const double origin_y, const double product_half_height_m)
{
  LookResult result;
  std::int64_t announced_ns = 0;
  if (!prepare_station_look(
      source_object_id, x, y, origin_x, origin_y, product_half_height_m, result, announced_ns))
  {
    return result;
  }
  // The look window starts at the announcement, not after the gate: the duty may serve and
  // publish the verdict while the gate is still settling.
  return look(source_object_id, announced_ns, look_timeout_);
}

InspectStationNode::LookResult InspectStationNode::look(
  const std::string & source_object_id, const std::int64_t since_ns,
  const std::chrono::milliseconds timeout)
{
  LookResult result;
  const auto deadline = node_->now() + rclcpp::Duration::from_nanoseconds(
    std::chrono::duration_cast<std::chrono::nanoseconds>(timeout).count());
  bool saw_any = false;
  while (true) {
    if (stop_requested()) {
      result.aborted = true;
      result.detail = "the inspection was canceled while waiting for the station look";
      return result;
    }

    std::optional<Observation> newest;
    rclcpp::Time newest_stamp;
    {
      std::scoped_lock lock(mutex_);
      for (const StampedObservation & entry : observations_) {
        if (entry.received.nanoseconds() < since_ns ||
          entry.observation.source_object_id != source_object_id ||
          entry.observation.status != Observation::STATUS_OK)
        {
          continue;
        }
        // Perception B1: the placed-pose hint is a separate observation. It moves the object to
        // the pad for the world-state gate, but it must not end this look or count as a verdict.
        if (!inspect_station::is_station_verdict(entry.observation.identity_evidence_kinds)) {
          continue;
        }
        if (!newest || entry.received >= newest_stamp) {
          newest = entry.observation;
          newest_stamp = entry.received;
        }
      }
    }
    if (newest) {
      saw_any = true;
      result.sku = newest->has_sku ? newest->sku : std::string();
      result.detail = newest->identity_reason;
      result.verdict = inspect_station::station_observation_verdict(
        inspect_station::is_station_verdict(newest->identity_evidence_kinds),
        newest->has_sku, newest->sku,
        newest->identity_state == Observation::IDENTITY_IDENTIFIED,
        newest->identity_state == Observation::IDENTITY_UNKNOWN_PRODUCT);
      result.matched =
        result.verdict == inspect_station::ObservationVerdict::kIdentified;
      for (std::size_t index = 0U;
        index < newest->identity_evidence_kinds.size() &&
        index < newest->identity_evidence_scores.size(); ++index)
      {
        if (newest->identity_evidence_kinds[index] == "relook_azimuth_delta_deg") {
          result.relook_azimuth_delta_deg =
            static_cast<double>(newest->identity_evidence_scores[index]);
          break;
        }
      }
      return result;
    }

    const rclcpp::Time now = node_->now();
    if (now >= deadline) {
      if (!saw_any) {
        result.aborted = true;
        result.detail = "no station observation of '" + source_object_id +
          "' arrived after the set-down; perception could not answer";
      }
      return result;
    }
    if (!sleep_until(std::min(
        deadline, now + rclcpp::Duration::from_nanoseconds(
          std::chrono::duration_cast<std::chrono::nanoseconds>(observation_poll_).count()))))
    {
      result.aborted = true;
      result.detail = "the inspection was canceled while waiting for the station look";
      return result;
    }
  }
}

void InspectStationNode::publish_station_target(
  const std::string & source_object_id, const double x, const double y, const double origin_x,
  const double origin_y, const double product_half_height_m)
{
  if (!station_target_publisher_) {
    return;
  }
  restocker_interfaces::msg::TrayProductReplaced message;
  message.header.stamp = node_->now();
  message.header.frame_id = planning_frame_;
  message.source_object_id = source_object_id;
  const double z = pad_surface_z_m_ + product_half_height_m;
  message.origin.x = origin_x;
  message.origin.y = origin_y;
  message.origin.z = z;
  message.placed.x = x;
  message.placed.y = y;
  message.placed.z = z;
  message.expect_within_m = confirm_look_budget_;
  message.placed_tolerance_m = confirm_claim_radius_m_;
  message.is_final = false;
  station_target_publisher_->publish(message);
}

void InspectStationNode::cancel_station_target(const std::string & source_object_id)
{
  if (!station_target_publisher_) {
    return;
  }
  restocker_interfaces::msg::TrayProductReplaced message;
  message.header.stamp = node_->now();
  message.header.frame_id = planning_frame_;
  message.source_object_id = source_object_id;
  message.origin.x = pad_x_m_;
  message.origin.y = pad_y_m_;
  message.origin.z = pad_surface_z_m_ + fallback_product_half_height_m_;
  message.placed = message.origin;
  message.expect_within_m = confirm_look_budget_;
  message.placed_tolerance_m = confirm_claim_radius_m_;
  message.is_final = true;
  station_target_publisher_->publish(message);
}

bool InspectStationNode::good_station_cycle(const TurnCycle & cycle) const noexcept
{
  // A cycle that ends with the world-state reservation still held is a stranded reservation: the
  // next reserve is refused and the cell deadlocks. Abort, exactly like a held product.
  return !cycle.object_held && !cycle.reservation_active &&
         (cycle.outcome == TurnReplace::Result::OUTCOME_TURNED_AND_REPLACED ||
         cycle.outcome == TurnReplace::Result::OUTCOME_REPLACED_NOT_RETRACKED);
}

bool InspectStationNode::product_left_held(const TurnCycle & cycle) const noexcept
{
  return cycle.object_held ||
         cycle.outcome == TurnReplace::Result::OUTCOME_HELD_OPERATOR_REQUIRED;
}

void InspectStationNode::finish_no_match(
  const std::string & source_object_id, const std::string & anchor_lane_id,
  const bool discard_if_unmatched, InspectOnStation::Result & result)
{
  std::string detail = "a full sweep found no name (" + std::to_string(result.steps) +
    " turn step(s), " + std::to_string(result.accumulated_turn_deg) + " deg)";
  cancel_station_target(source_object_id);
  if (!discard_if_unmatched) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kExhausted, false));
    result.detail = detail + "; the product stays on the station";
    return;
  }

  // A full turn found no name: the product leaves stock into the fixed box. The discard is a
  // turn-and-replace cycle with turn 0 and the DISCARD surface; it never re-tracks.
  const TurnCycle discard = run_turn_cycle(
    source_object_id, anchor_lane_id, 0.0, TurnReplace::Goal::SURFACE_DISCARD);
  if (discard.unavailable) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kAbort, false));
    result.detail = detail + "; the discard could not be sent: " + discard.detail;
    return;
  }
  if (discard.reservation_active) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kAbort, false));
    result.detail = detail +
      "; the discard left an active reservation (stranded): " + discard.detail;
    return;
  }
  if (discard.outcome == TurnReplace::Result::OUTCOME_DISCARDED) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kExhausted, true));
    result.detail = detail + "; the product was dropped in the discard box" +
      (discard.scrapped ? std::string(" and removed from stock") : std::string(
        " but the world state did not report it scrapped")) +
      ": " + discard.detail;
    return;
  }
  if (product_left_held(discard)) {
    result.outcome = inspect_result_code(
      inspect_station::resolve_outcome(inspect_station::LedgerAction::kAbort, false));
    result.detail = detail +
      "; the discard failed and the product may be held: " + discard.detail;
    return;
  }
  switch (discard.outcome) {
    case TurnReplace::Result::OUTCOME_REFUSED_UNCHANGED:
    case TurnReplace::Result::OUTCOME_FAILED_UNCHANGED:
    case TurnReplace::Result::OUTCOME_DECLINED_UNCHANGED:
    case TurnReplace::Result::OUTCOME_RETURNED_TO_ORIGINAL:
    case TurnReplace::Result::OUTCOME_TURNED_AND_REPLACED:
    case TurnReplace::Result::OUTCOME_REPLACED_NOT_RETRACKED:
      // The discard did not happen and the product is still on the station: no name, no box.
      result.outcome = inspect_result_code(
        inspect_station::resolve_outcome(inspect_station::LedgerAction::kExhausted, false));
      result.detail = detail +
        "; the discard did not complete, the product stays on the station: " + discard.detail;
      return;
    default:
      // Displaced, canceled or unknown: the arm's state cannot be vouched for.
      result.outcome = inspect_result_code(
        inspect_station::resolve_outcome(inspect_station::LedgerAction::kAbort, false));
      result.detail = detail +
        "; the discard ended displaced or unknown: " + discard.detail;
      return;
  }
}

void InspectStationNode::finish(
  const std::shared_ptr<InspectGoalHandle> & handle,
  const std::shared_ptr<InspectOnStation::Result> & result, const bool canceled)
{
  {
    std::scoped_lock lock(mutex_);
    busy_ = false;
    outstanding_.reset();
  }
  try {
    if (canceled && handle->is_canceling()) {
      handle->canceled(result);
      return;
    }
    handle->succeed(result);
  } catch (const std::exception & error) {
    RCLCPP_WARN(
      node_->get_logger(), "inspect station result could not be delivered: %s", error.what());
  } catch (...) {
    RCLCPP_WARN(node_->get_logger(), "inspect station result could not be delivered");
  }
}

void InspectStationNode::terminate_outstanding_goal() noexcept
{
  std::shared_ptr<InspectGoalHandle> handle;
  {
    std::scoped_lock lock(mutex_);
    handle = outstanding_.lock();
    outstanding_.reset();
    busy_ = false;
  }
  if (!handle) {
    return;
  }
  try {
    auto result = std::make_shared<InspectOnStation::Result>();
    result->outcome = InspectOnStation::Result::OUTCOME_ABORTED;
    result->detail = "the inspect station node shut down before this inspection completed";
    handle->abort(result);
  } catch (const std::exception & error) {
    RCLCPP_WARN(
      node_->get_logger(), "outstanding inspection could not be aborted at shutdown: %s",
      error.what());
  } catch (...) {
    RCLCPP_WARN(node_->get_logger(), "outstanding inspection could not be aborted at shutdown");
  }
}

bool InspectStationNode::sleep_until(const rclcpp::Time & deadline)
{
  while (true) {
    if (stop_requested()) {
      return false;
    }
    const rclcpp::Time now = node_->now();
    if (now >= deadline) {
      return true;
    }
    auto remaining = std::chrono::nanoseconds((deadline - now).nanoseconds());
    const auto slice = std::min(remaining, std::chrono::nanoseconds(50'000'000));
    if (slice.count() <= 0) {
      return !stop_requested();
    }
    std::this_thread::sleep_for(slice);
  }
}

}  // namespace restocker_task_executor
