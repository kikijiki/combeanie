// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <restocker_interfaces/action/inspect_on_station.hpp>
#include <restocker_interfaces/action/survey_viewpoint.hpp>
#include <restocker_interfaces/action/turn_replace_product.hpp>
#include <restocker_interfaces/msg/object_observation.hpp>
#include <restocker_interfaces/msg/tray_product_replaced.hpp>
#include <restocker_interfaces/srv/get_world_state.hpp>

#include "restocker_task_executor/inspect_station_ledger.hpp"

namespace restocker_task_executor
{

class ProductCollisionCatalog;

// The CMB-126 inspection-station action server.
//
// It owns no motion: every placement, bounded turn and discard is one TurnReplaceProduct goal with
// target_surface = INSPECTION_STATION or DISCARD. Before every station look it builds the pilot's
// direct pad confirm pose (0.30 m at 36 degrees on the robot side, boresight at the product centre)
// and moves the wrist camera there with one /survey_viewpoint leg. It then announces one station
// look on /perception/station_confirm_target, gates on the world state holding the product on the
// pad (tracked, free, stable), and reads the identity duty's observation from
// /perception/object_observations. The ladder is re-opened per step by the duty; this node only
// chooses the bounded turn and applies the stop rules.
//
// Exactly as the tray survey, the action-server callbacks return immediately and the cycle runs on
// a worker thread, so a cancel can arrive while a child goal is in flight. The product is never
// left held by this node's own logic: every non-good TurnReplaceProduct outcome stops the cycle,
// and a held outcome or a stranded reservation is reported ABORTED for an operator.
//
// Unknown-class station sources are not enabled by the shipped launch: turn_replace's
// station.unknown_source_radius_m / station.unknown_source_height_m stay unset, so an
// Unknown-class front is refused before motion. Known-class unnameable fronts (the campaign's
// identity-unresolved products) are unaffected.
class InspectStationNode
{
public:
  explicit InspectStationNode(const rclcpp::NodeOptions & options);

  InspectStationNode(const InspectStationNode &) = delete;
  InspectStationNode & operator=(const InspectStationNode &) = delete;
  InspectStationNode(InspectStationNode &&) = delete;
  InspectStationNode & operator=(InspectStationNode &&) = delete;

  ~InspectStationNode();

  [[nodiscard]] rclcpp::Node::SharedPtr node() const {return node_;}

private:
  using InspectOnStation = restocker_interfaces::action::InspectOnStation;
  using TurnReplace = restocker_interfaces::action::TurnReplaceProduct;
  using SurveyViewpoint = restocker_interfaces::action::SurveyViewpoint;
  using GetWorldState = restocker_interfaces::srv::GetWorldState;
  using Observation = restocker_interfaces::msg::ObjectObservation;
  using InspectGoalHandle = rclcpp_action::ServerGoalHandle<InspectOnStation>;
  using TurnGoalHandle = rclcpp_action::ClientGoalHandle<TurnReplace>;
  using ViewpointGoalHandle = rclcpp_action::ClientGoalHandle<SurveyViewpoint>;

  template<typename Value>
  [[nodiscard]] Value declare(const std::string & name, const Value & fallback)
  {
    return node_->has_parameter(name) ? node_->get_parameter(name).get_value<Value>() :
           node_->declare_parameter<Value>(name, fallback);
  }

  [[nodiscard]] bool stop_requested() const;
  [[nodiscard]] bool shutdown_requested() const;
  void request_stop(bool canceling);

  [[nodiscard]] rclcpp_action::GoalResponse handle_goal(const InspectOnStation::Goal & goal);
  void start(const std::shared_ptr<InspectGoalHandle> & handle);
  void run(const std::shared_ptr<InspectGoalHandle> & handle);
  void execute(
    const std::shared_ptr<InspectGoalHandle> & handle, const InspectOnStation::Goal & goal,
    InspectOnStation::Result & result);

  // One TurnReplaceProduct cycle, normalized. A station cycle records where the action set the
  // product down (its planned target x/y) so the station confirm viewpoint and the look can use it.
  struct TurnCycle
  {
    bool unavailable{false};
    bool stopped_by_cancel{false};
    std::uint8_t outcome{TurnReplace::Result::OUTCOME_UNSET};
    std::string detail;
    bool object_held{false};
    bool reservation_active{false};
    bool scrapped{false};
    bool has_final_pose{false};
    geometry_msgs::msg::Pose final_pose;
    bool has_set_down{false};
    double set_down_x{0.0};
    double set_down_y{0.0};
  };
  [[nodiscard]] TurnCycle run_turn_cycle(
    const std::string & source_object_id, const std::string & anchor_lane_id, double turn_deg,
    std::uint8_t target_surface);

  // One station look's verdict, read from /perception/object_observations after `since_ns`.
  struct LookResult
  {
    inspect_station::ObservationVerdict verdict{inspect_station::ObservationVerdict::kPending};
    std::optional<double> relook_azimuth_delta_deg;
    std::string sku;
    std::string detail;
    bool matched{false};
    bool aborted{false};
    bool pad_gate_failed{false};
  };
  // The station look: build the pilot's direct pad confirm pose for the product centre, move there
  // with one /survey_viewpoint leg, announce the station target, gate on the world state holding
  // the product on the pad, and read the identity duty's observation. A motion or gate failure is
  // `aborted`.
  [[nodiscard]] LookResult station_look(
    const std::string & source_object_id, double x, double y, double origin_x, double origin_y,
    double product_half_height_m);
  // The first half of a look: command the confirm view, wait for its arrival, let the camera
  // settle, announce the station target, and pass the pad gate. Returns false without publishing
  // a target when the view did not arrive; `pad_gate_failed` distinguishes a gate failure from a
  // motion/cancel failure.
  [[nodiscard]] bool prepare_station_look(
    const std::string & source_object_id, double x, double y, double origin_x, double origin_y,
    double product_half_height_m, LookResult & result, std::int64_t & announced_ns);
  [[nodiscard]] LookResult look(
    const std::string & source_object_id, std::int64_t since_ns,
    std::chrono::milliseconds timeout);
  [[nodiscard]] bool run_viewpoint_leg(
    const inspect_station::PadConfirmPose & pose, const std::string & label,
    std::string & detail);
  [[nodiscard]] bool move_to_confirm_view(
    const std::string & source_object_id, double x, double y, double product_half_height_m,
    double standoff_m, double elevation_deg, const std::string & label, std::string & detail);
  // The post-place gate: the world state must hold this product tracked, free, within
  // `pad_pose_tolerance_m_` of the pad in x/y, and settled for `pad_settle_` before a look.
  [[nodiscard]] bool confirm_pad_world_state(
    const std::string & source_object_id, double pad_x, double pad_y, double expected_z,
    std::string & detail);

  // CMB-126/B2: the campaign's pre-transfer refresh. A match's context is remembered so a
  // refresh request can re-command the same confirm viewpoint and take one more look without
  // re-running the sweep or the place.
  struct MatchContext
  {
    std::string source_object_id;
    double x{0.0};
    double y{0.0};
    double origin_x{0.0};
    double origin_y{0.0};
    double product_half_height_m{0.0};
  };
  void remember_match(const MatchContext & context);
  void on_refresh_request(
    const restocker_interfaces::msg::TrayProductReplaced::ConstSharedPtr & message);
  void run_refresh(const MatchContext & context);

  void publish_station_target(
    const std::string & source_object_id, double x, double y, double origin_x, double origin_y,
    double product_half_height_m);
  void cancel_station_target(const std::string & source_object_id);
  // The placed point's height above the pad: half the resolved product's catalogue height, from
  // the observation's product class and (when named) SKU. Falls back to the configured value when
  // the class is unknown or resolves to no catalogue geometry.
  [[nodiscard]] double product_half_height_m(const Observation & observation) const;
  [[nodiscard]] bool good_station_cycle(const TurnCycle & cycle) const noexcept;
  [[nodiscard]] bool product_left_held(const TurnCycle & cycle) const noexcept;
  // The terminal branch for a sweep that found no name: the optional discard in the fixed box.
  void finish_no_match(
    const std::string & source_object_id, const std::string & anchor_lane_id,
    bool discard_if_unmatched, InspectOnStation::Result & result);
  [[nodiscard]] bool sleep_until(const rclcpp::Time & deadline);

  void terminate_outstanding_goal() noexcept;
  void finish(
    const std::shared_ptr<InspectGoalHandle> & handle,
    const std::shared_ptr<InspectOnStation::Result> & result, bool canceled);

  rclcpp::Node::SharedPtr node_;
  std::string planning_frame_;
  std::string turn_action_name_;
  std::string viewpoint_action_name_;
  std::string observation_topic_;
  std::string station_target_topic_;
  std::string world_state_service_name_;
  std::string station_refresh_topic_;
  double pad_x_m_{-1.10};
  double pad_y_m_{-0.80};
  double pad_surface_z_m_{0.75};
  // Only the fallback: a known product class resolves its height from the catalogue.
  double fallback_product_half_height_m_{0.145};
  std::string product_catalog_path_;
  std::unique_ptr<ProductCollisionCatalog> product_catalog_;
  double confirm_claim_radius_m_{0.05};
  double confirm_look_budget_{10.0};
  // The pilot's direct pad confirm pose: 0.30 m standoff for products up to
  // `confirm_tall_height_m`, 0.35 m for taller ones, at 36 degrees above the pad on the robot
  // side, boresight at the product centre (no tray framing solver).
  double confirm_standoff_m_{0.30};
  double confirm_tall_standoff_m_{0.38};
  double confirm_tall_height_m_{0.21};
  double confirm_elevation_deg_{36.0};
  // The turn stance is separate from the look stance: the look uses the framing standoff, but
  // every turn (and every retry) commands this grasp-reachable 0.30 m / 36-degree stance.
  double turn_stance_standoff_m_{0.30};
  double turn_stance_elevation_deg_{36.0};
  double confirm_position_tolerance_m_{0.0};
  double confirm_orientation_tolerance_rad_{0.0};
  std::chrono::milliseconds look_timeout_{120000};
  std::chrono::milliseconds view_settle_{400};
  std::chrono::milliseconds turn_server_wait_{2000};
  std::chrono::milliseconds viewpoint_server_wait_{2000};
  std::chrono::milliseconds observation_poll_{100};
  std::uint32_t max_turn_retries_{1U};
  std::uint32_t max_place_retries_{1U};
  std::uint32_t max_view_retries_{1U};
  // The post-place world-state gate (the pilot's PAD_POSE_TOLERANCE_M / 3 s settle).
  double pad_pose_tolerance_m_{0.08};
  double pad_z_tolerance_m_{0.02};
  double pad_settle_move_m_{0.002};
  std::chrono::milliseconds pad_settle_{3000};
  std::chrono::milliseconds pad_gate_timeout_{10000};
  std::chrono::milliseconds snapshot_timeout_{2000};
  inspect_station::StepLedgerConfig ledger_config_;

  rclcpp_action::Client<TurnReplace>::SharedPtr turn_client_;
  rclcpp_action::Client<SurveyViewpoint>::SharedPtr viewpoint_client_;
  rclcpp::Client<GetWorldState>::SharedPtr world_state_client_;
  rclcpp::Publisher<restocker_interfaces::msg::TrayProductReplaced>::SharedPtr
    station_target_publisher_;
  rclcpp::Subscription<Observation>::SharedPtr observation_subscription_;
  rclcpp::Subscription<restocker_interfaces::msg::TrayProductReplaced>::SharedPtr
    refresh_subscription_;

  struct StampedObservation
  {
    rclcpp::Time received;
    Observation observation;
  };
  mutable std::mutex mutex_;
  std::vector<StampedObservation> observations_;
  std::optional<MatchContext> last_match_;
  bool busy_{false};
  bool cancel_requested_{false};
  bool shutdown_{false};

  rclcpp_action::Server<InspectOnStation>::SharedPtr server_;
  std::thread worker_;
  std::thread refresh_worker_;
  std::weak_ptr<InspectGoalHandle> outstanding_;
};

}  // namespace restocker_task_executor
