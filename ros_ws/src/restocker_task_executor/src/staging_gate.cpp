// Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
//
// SPDX-License-Identifier: MIT

// CMB-117B staging gate: the offline MoveIt check of a staging cycle (carry a front product out of
// its column along the aisle, turn it by +-90 degrees at a free spot, set it down; or return it the
// way it came). No Gazebo, no world state: move_group plans against a planning scene seeded from a
// dev scene file; the real MoveItMotionPort plans every leg; the "controllers" below jump to the end
// of each trajectory. Planning, collision checking and the held-product tilt bound are the shipped
// ones; execution, dynamics, perception and the attach saga are not exercised.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/srv/get_cartesian_path.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include "restocker_task_executor/gripper_geometry.hpp"
#include "restocker_task_executor/manipulation_geometry.hpp"
#include "restocker_task_executor/moveit_motion_port.hpp"
#include "restocker_task_executor/planning_scene_attachment.hpp"
#include "restocker_task_executor/scene_geometry.hpp"
#include "restocker_task_executor/transfer_path_constraints.hpp"
#include "restocker_task_executor/turn_replace_geometry.hpp"

namespace restocker_task_executor
{
namespace
{

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using FjtHandle = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
using namespace std::chrono_literals;

constexpr double kPi = 3.14159265358979323846;
constexpr double kTraySurfaceZ = 0.570;
constexpr double kGraspHeightAboveBase = 0.111;
constexpr double kTurnLegDeg = 15.0;
constexpr double kPregraspDistance = 0.18;
constexpr double kReturnRetreat = 0.18;
constexpr double kSettleClearance = 0.002;

std::string json_escape(const std::string & text)
{
  std::string out;
  for (const char c : text) {
    if (c == '"' || c == '\\') {out += '\\'; out += c;} else if (c == '\n') {out += ' ';} else {
      out += c;
    }
  }
  return out;
}

// The robot side: joint states and instant trajectory execution.
class FakeRobot
{
public:
  explicit FakeRobot(rclcpp::Node::SharedPtr node)
  : node_(std::move(node))
  {
    publisher_ = node_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);
    for (const std::string name : {"arm_controller", "rail_controller", "gripper_controller"}) {
      servers_.push_back(
        rclcpp_action::create_server<FollowJointTrajectory>(
          node_, "/" + name + "/follow_joint_trajectory",
          [](const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJointTrajectory::Goal>) {
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          },
          [](const std::shared_ptr<FjtHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
          [this](const std::shared_ptr<FjtHandle> handle) {
            std::thread([this, handle]() {execute(handle);}).detach();
          }));
    }
    reset();
    timer_ = node_->create_wall_timer(20ms, [this]() {publish();});
  }

  void reset()
  {
    std::lock_guard lock(mutex_);
    positions_ = {
      {"rail_joint", 0.0}, {"shoulder_pan_joint", 0.0}, {"shoulder_lift_joint", -1.57},
      {"elbow_joint", 0.0}, {"wrist_1_joint", -1.57}, {"wrist_2_joint", 0.0},
      {"wrist_3_joint", 0.0}, {"left_finger_joint", 0.0}, {"right_finger_joint", 0.0}};
  }

  void set_fingers(double position)
  {
    std::lock_guard lock(mutex_);
    positions_["left_finger_joint"] = position;
    positions_["right_finger_joint"] = position;
  }

  [[nodiscard]] sensor_msgs::msg::JointState state() const
  {
    std::lock_guard lock(mutex_);
    sensor_msgs::msg::JointState message;
    message.header.stamp = node_->now();
    for (const auto & [name, value] : positions_) {
      message.name.push_back(name);
      message.position.push_back(value);
      message.velocity.push_back(0.0);
    }
    return message;
  }

  void publish() {publisher_->publish(state());}

private:
  void execute(const std::shared_ptr<FjtHandle> handle)
  {
    const auto goal = handle->get_goal();
    if (!goal->trajectory.points.empty()) {
      std::lock_guard lock(mutex_);
      const auto & last = goal->trajectory.points.back();
      for (std::size_t i = 0; i < goal->trajectory.joint_names.size() && i < last.positions.size();
        ++i)
      {
        positions_[goal->trajectory.joint_names[i]] = last.positions[i];
      }
    }
    publish();
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
    handle->succeed(result);
  }

  rclcpp::Node::SharedPtr node_;
  mutable std::mutex mutex_;
  std::map<std::string, double> positions_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<rclcpp_action::Server<FollowJointTrajectory>::SharedPtr> servers_;
};

struct LegRecord
{
  std::string label;
  std::string outcome;
  std::string detail;
  double seconds{0.0};
  bool checked{false};
  bool valid{true};
  std::size_t contacts{0U};
};

struct RunRecord
{
  int seed{0};
  std::string product;
  std::string mode;
  double turn_deg{0.0};
  bool geometry_refused{false};
  std::string refusal;
  double spot_x{0.0};
  double spot_y{0.0};
  double margin_m{0.0};
  int spots_tried{0};
  int declined_spots{0};
  bool complete{false};
  std::string failed_leg;
  std::vector<LegRecord> legs;
};

struct ScenarioProduct
{
  std::string source;
  std::string geometry_key;
  Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  double radius{0.0};
  bool is_box{false};
};

class Gate
{
public:
  explicit Gate(const rclcpp::NodeOptions & options)
  : node_(std::make_shared<rclcpp::Node>("staging_gate", options))
  {
    scenario_dir_ = declare<std::string>("scenario_dir", "");
    out_path_ = declare<std::string>("out_path", "/tmp/staging_gate.jsonl");
    seeds_ = declare<std::vector<int64_t>>("seeds", std::vector<int64_t>{948});
    modes_ = declare<std::vector<std::string>>("modes", std::vector<std::string>{"forward"});
    products_per_scene_ = static_cast<int>(declare<int64_t>("products_per_scene", 3));
    pad_ = declare<bool>("pad", false);
    only_product_ = declare<std::string>("only_product", "");
    turn_bound_deg_ = declare<double>("turn_bound_deg", 90.0);
    chain_turn_ = declare<bool>("chain_turn", true);
    retreat_in_chain_ = declare<bool>("retreat_in_chain", true);
    chain_upto_ = declare<int>("chain_upto", -1);
    ik_attempts_ = static_cast<std::size_t>(declare<int64_t>("ik_attempts", 0));
    rail_limit_m_ = declare<double>("rail_limit_m", 0.0);
    rail_offset_m_ = declare<double>("rail_offset_m", 0.0);
    rail_mode_ = static_cast<int>(declare<int64_t>("rail_mode", 0));
    spot_ignores_others_ = declare<bool>("spot_ignores_others", false);
    inflate_m_ = declare<double>("inflate_m", 0.0);
    inflate_only_ = declare<std::vector<std::string>>("inflate_only", std::vector<std::string>{});
    inflate_only_.erase(
      std::remove_if(
        inflate_only_.begin(), inflate_only_.end(), [](const std::string & c) {
          return c.empty();
        }),
      inflate_only_.end());
    spot_candidates_ = static_cast<std::size_t>(declare<int64_t>("spot_candidates", 1));
    replay_cases_ = declare<std::vector<std::string>>("replay_cases", std::vector<std::string>{});
    repeats_ = static_cast<int>(declare<int64_t>("repeats", 1));
    replay_cases_.erase(
      std::remove_if(
        replay_cases_.begin(), replay_cases_.end(), [](const std::string & c) {
          return c.empty();
        }),
      replay_cases_.end());
    workcell_description_ = declare<std::string>("workcell_description", "");
    const auto catalog_path = declare<std::string>("product_catalog_path", "");
    const auto geometry_path = declare<std::string>("workcell_geometry_path", "");
    const auto gripper_path = declare<std::string>("gripper_geometry_path", "");
    planning_time_ = std::chrono::milliseconds(declare<int64_t>("planning_timeout_ms", 20000));
    auto catalog = ProductCollisionCatalog::load(catalog_path);
    if (!catalog) {throw std::invalid_argument(catalog.error().detail);}
    catalog_ = std::make_unique<ProductCollisionCatalog>(std::move(catalog.value()));
    auto geometry = load_manipulation_geometry(geometry_path);
    if (!geometry) {throw std::invalid_argument(geometry.error().detail);}
    workcell_ = std::move(geometry.value());
    auto gripper = load_gripper_staging_geometry(gripper_path);
    if (!gripper) {throw std::invalid_argument(gripper.error().detail);}
    gripper_ = std::move(gripper.value());
    world_from_shelf_.translation() = Eigen::Vector3d(0.0, 0.55, 0.75);

    fake_ = std::make_unique<FakeRobot>(node_);
    apply_client_ =
      node_->create_client<moveit_msgs::srv::ApplyPlanningScene>("/apply_planning_scene");
    validity_client_ =
      node_->create_client<moveit_msgs::srv::GetStateValidity>("/check_state_validity");
    scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    cartesian_client_ =
      node_->create_client<moveit_msgs::srv::GetCartesianPath>("/compute_cartesian_path");
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(node_);
    spinner_ = std::thread([this]() {executor_->spin();});

    rclcpp::NodeOptions motion_options;
    motion_options.automatically_declare_parameters_from_overrides(true);
    motion_options.parameter_overrides(node_->get_node_options().parameter_overrides());
    MoveItMotionPortConfig motion_config;
    motion_config.planning_frame = "world";
    motion_config.require_planning_scene_authority = false;
    motion_ = std::make_unique<MoveItMotionPort>(
      motion_options, motion_config,
      "staging_gate_motion_client");
  }

  ~Gate()
  {
    if (motion_) {motion_->shutdown();}
    executor_->cancel();
    if (spinner_.joinable()) {spinner_.join();}
  }

  int run()
  {
    if (!wait_for_backend()) {
      RCLCPP_ERROR(node_->get_logger(), "move_group or the motion port did not come up");
      return 2;
    }
    std::ofstream out(out_path_, std::ios::app);
    // Replay of cases recorded from a simulator run: "seed;source;turn_deg;remove=a,b;move=src:x:y,src:x:y".
    for (const auto & text : replay_cases_) {
      std::vector<std::string> parts;
      {
        std::stringstream stream(text);
        std::string piece;
        while (std::getline(stream, piece, ';')) {parts.push_back(piece);}
      }
      if (parts.size() < 3U) {continue;}
      const int seed = std::stoi(parts[0]);
      if (!load_scene(seed)) {return 3;}
      forced_spot_.reset();
      hidden_.clear();
      for (std::size_t k = 3U; k < parts.size(); ++k) {
        const auto split = [](const std::string & value, char separator) {
          std::vector<std::string> pieces;
          std::stringstream stream(value);
          std::string piece;
          while (std::getline(stream, piece, separator)) {pieces.push_back(piece);}
          return pieces;
        };
        if (parts[k].rfind("hide=", 0) == 0) {
          for (const auto & name : split(parts[k].substr(5), ',')) {hidden_.insert(name);}
        } else if (parts[k].rfind("spot=", 0) == 0) {
          const auto fields = split(parts[k].substr(5), ':');
          if (fields.size() == 2U) {
            forced_spot_ = Eigen::Vector2d(std::stod(fields[0]), std::stod(fields[1]));
          }
        } else if (parts[k].rfind("remove=", 0) == 0) {
          for (const auto & name : split(parts[k].substr(7), ',')) {
            scene_.erase(
              std::remove_if(
                scene_.begin(), scene_.end(), [&](const ScenarioProduct & p) {
                  return p.source == name;
                }),
              scene_.end());
          }
        } else if (parts[k].rfind("move=", 0) == 0) {
          for (const auto & entry : split(parts[k].substr(5), ',')) {
            const auto fields = split(entry, ':');
            // "sim:stock_x:x:y" -> source "sim:stock_x"
            if (fields.size() != 4U) {continue;}
            const std::string name = fields[0] + ":" + fields[1];
            for (auto & p : scene_) {
              if (p.source == name) {
                p.pose.translation().x() = std::stod(fields[2]);
                p.pose.translation().y() = std::stod(fields[3]);
              }
            }
          }
        }
      }
      for (const auto & p : scene_) {
        if (p.source != parts[1]) {continue;}
        for (int repeat = 0; repeat < repeats_; ++repeat) {
          RunRecord record = run_cycle(seed, p, "forward", std::stod(parts[2]));
          out << to_json(record) << std::endl;
          RCLCPP_INFO(
            node_->get_logger(), "RESULT replay seed %d %s turn %+.0f: %s%s", record.seed,
            record.product.c_str(),
            record.turn_deg,
            record.geometry_refused ? "GEOMETRY_REFUSED" :
            (record.complete ? "COMPLETE" : "FAILED at "),
            record.failed_leg.c_str());
        }
      }
    }
    if (!replay_cases_.empty()) {return 0;}
    for (const auto seed : seeds_) {
      if (!load_scene(static_cast<int>(seed))) {return 3;}
      const auto picks = pick_products();
      for (std::size_t index = 0; index < picks.size(); ++index) {
        for (const auto & mode : modes_) {
          for (const double sign : {1.0, -1.0}) {
            // Ladder runs: one sign per product, alternating.
            if (mode == "ladder" && ((index % 2U == 0U) != (sign > 0.0))) {continue;}
            RunRecord record = run_cycle(
              static_cast<int>(seed), picks[index], mode,
              sign * turn_bound_deg_);
            out << to_json(record) << std::endl;
            if (mode == "return" && record.complete) {
              // The staged product stands at its spot now: put it back into the slot it stood in (turn 0, forced spot).
              ScenarioProduct staged = picks[index];
              for (auto & p : scene_) {
                if (p.source == staged.source) {
                  p.pose.translation().x() = record.spot_x;
                  p.pose.translation().y() = record.spot_y;
                  staged = p;
                }
              }
              forced_spot_ = Eigen::Vector2d(
                picks[index].pose.translation().x(),
                picks[index].pose.translation().y());
              RunRecord back = run_cycle(static_cast<int>(seed), staged, "return_leg", 0.0);
              forced_spot_.reset();
              for (auto & p : scene_) {
                if (p.source == staged.source) {p.pose = picks[index].pose;}
              }
              out << to_json(back) << std::endl;
              RCLCPP_INFO(
                node_->get_logger(), "RESULT return seed %d %s: %s%s", back.seed,
                back.product.c_str(),
                back.geometry_refused ? "GEOMETRY_REFUSED" :
                (back.complete ? "COMPLETE" : "FAILED at "),
                back.failed_leg.c_str());
            }
            RCLCPP_INFO(
              node_->get_logger(), "RESULT seed %d %s %s turn %+.0f: %s%s", record.seed,
              record.product.c_str(), record.mode.c_str(), record.turn_deg,
              record.geometry_refused ? "GEOMETRY_REFUSED" :
              (record.complete ? "COMPLETE" : "FAILED at "),
              record.failed_leg.c_str());
          }
        }
      }
    }
    return 0;
  }

private:
  template<typename T>
  T declare(const std::string & name, const T & fallback)
  {
    return node_->has_parameter(name) ? node_->get_parameter(name).get_value<T>() :
           node_->declare_parameter<T>(name, fallback);
  }

  bool wait_for_backend()
  {
    const auto deadline = std::chrono::steady_clock::now() + 120s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (apply_client_->service_is_ready() && validity_client_->service_is_ready() &&
        motion_->ready())
      {
        std::this_thread::sleep_for(2s);
        return true;
      }
      std::this_thread::sleep_for(500ms);
    }
    return false;
  }

  [[nodiscard]] double footprint_radius(const std::string & key) const
  {
    const auto & entries = catalog_->entries();
    const auto found = entries.find(key);
    if (found == entries.end()) {return 0.06;}
    const auto & p = found->second.primitive;
    if (p.type == shape_msgs::msg::SolidPrimitive::BOX && p.dimensions.size() >= 2U) {
      return 0.5 * std::hypot(p.dimensions[0], p.dimensions[1]);
    }
    return p.dimensions.size() >= 2U ? p.dimensions[1] : 0.06;
  }

  bool load_scene(int seed)
  {
    const auto path = std::filesystem::path(scenario_dir_) /
      ("scene_" + std::to_string(seed) + ".products.yaml");
    auto products = load_scenario_products(path);
    if (!products) {
      RCLCPP_ERROR(node_->get_logger(), "scene %d: %s", seed, products.error().detail.c_str());
      return false;
    }
    scene_.clear();
    for (const auto & p : products.value()) {
      ScenarioProduct sp;
      sp.source = p.source_object_id;
      sp.geometry_key = p.geometry_key;
      sp.pose = p.planning_from_product;
      sp.radius = footprint_radius(p.geometry_key);
      sp.is_box = p.geometry_key.rfind("box.", 0) == 0;
      scene_.push_back(sp);
    }
    return true;
  }

  // Graspable front-of-column tray products, left end / middle / right end of the front row.
  std::vector<ScenarioProduct> pick_products() const
  {
    std::vector<ScenarioProduct> stock;
    for (const auto & p : scene_) {
      if (p.source.find("stock_") != std::string::npos) {stock.push_back(p);}
    }
    std::vector<ScenarioProduct> front;
    for (const auto & p : stock) {
      if (p.is_box) {continue;}
      bool is_front = true;
      for (const auto & q : stock) {
        if (&q != &p &&
          std::abs(q.pose.translation().x() - p.pose.translation().x()) <= 0.5 * p.radius &&
          q.pose.translation().y() > p.pose.translation().y() + 0.001)
        {
          is_front = false;
        }
      }
      if (is_front) {front.push_back(p);}
    }
    std::sort(
      front.begin(), front.end(), [](const auto & a, const auto & b) {
        return a.pose.translation().x() < b.pose.translation().x();
      });
    std::vector<ScenarioProduct> picks;
    if (front.empty()) {return picks;}
    picks.push_back(front.front());
    if (front.size() > 2U) {picks.push_back(front[front.size() / 2U]);}
    if (front.size() > 1U) {picks.push_back(front.back());}
    if (!only_product_.empty()) {
      std::vector<ScenarioProduct> one;
      for (const auto & p : picks) {
        if (p.source.find(only_product_) != std::string::npos) {one.push_back(p);}
      }
      return one;
    }
    if (products_per_scene_ > 0 && picks.size() > static_cast<std::size_t>(products_per_scene_)) {
      picks.resize(static_cast<std::size_t>(products_per_scene_));
    }
    return picks;
  }

  [[nodiscard]] static std::string declared_id(const std::string & source)
  {
    return "restocker/declared/" + source;
  }

  // move_group answers success=false when a diff's world REMOVE finds the object already consumed by
  // the attach in the same diff; the projector tolerates that and verifies the scene instead.
  bool is_attached(const std::string & id)
  {
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components =
      moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS;
    auto future = scene_client_->async_send_request(request);
    if (future.wait_for(10s) != std::future_status::ready) {return false;}
    const auto response = future.get();
    std::string seen;
    for (const auto & a : response->scene.robot_state.attached_collision_objects) {
      seen += " " + a.object.id;
      if (a.object.id == id) {return true;}
    }
    RCLCPP_WARN(
      node_->get_logger(), "attached objects in the scene:%s (wanted %s)", seen.c_str(),
      id.c_str());
    return false;
  }

  bool world_has(const std::string & id)
  {
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components =
      moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY;
    auto future = scene_client_->async_send_request(request);
    if (future.wait_for(10s) != std::future_status::ready) {return false;}
    const auto response = future.get();
    for (const auto & o : response->scene.world.collision_objects) {
      if (o.id == id) {return true;}
    }
    return false;
  }

  bool apply_scene(const moveit_msgs::msg::PlanningScene & diff)
  {
    auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    request->scene = diff;
    request->scene.is_diff = true;
    auto future = apply_client_->async_send_request(request);
    if (future.wait_for(15s) != std::future_status::ready) {return false;}
    const bool success = future.get()->success;
    if (!success) {
      RCLCPP_WARN(
        node_->get_logger(),
        "apply_planning_scene answered success=false (%zu world ops, %zu attached ops)",
        diff.world.collision_objects.size(), diff.robot_state.attached_collision_objects.size());
    }
    return success;
  }

  // Everything back to the scene file: workcell, every declared product, nothing attached.
  bool reset_scene()
  {
    moveit_msgs::msg::PlanningScene diff;
    diff.robot_state.is_diff = true;
    for (const auto & id : tracked_ids_) {
      moveit_msgs::msg::CollisionObject remove;
      remove.header.frame_id = "world";
      remove.id = id;
      remove.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      diff.world.collision_objects.push_back(remove);
    }
    for (const auto & id : attached_ids_) {
      moveit_msgs::msg::AttachedCollisionObject detach;
      detach.link_name = "gripper";
      detach.object.id = id;
      detach.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      diff.robot_state.attached_collision_objects.push_back(detach);
    }
    attached_ids_.clear();
    if (!tracked_ids_.empty() || !diff.robot_state.attached_collision_objects.empty()) {
      (void)apply_scene(diff);
    }
    tracked_ids_.clear();
    moveit_msgs::msg::PlanningScene add;
    auto workcell = extract_workcell_collision_objects(
      workcell_description_, "world",
      world_from_shelf_);
    if (!workcell) {return false;}
    for (auto & object : workcell.value()) {
      object.operation = moveit_msgs::msg::CollisionObject::ADD;
      add.world.collision_objects.push_back(object);
      tracked_ids_.insert(object.id);
    }
    for (const auto & p : scene_) {
      const auto geometry = catalog_->entries().find(p.geometry_key);
      if (geometry == catalog_->entries().end()) {return false;}
      auto object = make_declared_product_collision_object(
        p.source, "world", p.pose,
        geometry->second);
      if (!object) {return false;}
      if (inflate_m_ > 0.0 && p.source != moved_source_ && !object.value().primitives.empty() &&
        (inflate_only_.empty() || std::find(
          inflate_only_.begin(), inflate_only_.end(),
          p.source) != inflate_only_.end()) &&
        object.value().primitives.front().type == shape_msgs::msg::SolidPrimitive::CYLINDER)
      {
        object.value().primitives.front().dimensions[shape_msgs::msg::SolidPrimitive::
          CYLINDER_RADIUS] += inflate_m_;
      }
      object.value().operation = moveit_msgs::msg::CollisionObject::ADD;
      add.world.collision_objects.push_back(object.value());
      tracked_ids_.insert(object.value().id);
      declared_ids_[p.source] = object.value().id;
    }
    if (pad_) {
      for (const double side : {-1.0, 1.0}) {
        moveit_msgs::msg::CollisionObject pad;
        pad.header.frame_id = "world";
        pad.id = side < 0.0 ? "staging_pad_left" : "staging_pad_right";
        shape_msgs::msg::SolidPrimitive box;
        box.type = shape_msgs::msg::SolidPrimitive::BOX;
        box.dimensions = {0.50, 0.50, 0.04};
        pad.primitives.push_back(box);
        geometry_msgs::msg::Pose pose;
        pose.position.x = side * 0.95;
        pose.position.y = -0.80;
        pose.position.z = kTraySurfaceZ - 0.02;
        pose.orientation.w = 1.0;
        pad.primitive_poses.push_back(pose);
        pad.operation = moveit_msgs::msg::CollisionObject::ADD;
        add.world.collision_objects.push_back(pad);
        tracked_ids_.insert(pad.id);
      }
    }
    return apply_scene(add);
  }

  [[nodiscard]] static std::string to_json(const RunRecord & r)
  {
    std::ostringstream out;
    out << "{\"seed\":" << r.seed << ",\"product\":\"" << json_escape(r.product) <<
      "\",\"mode\":\"" << r.mode
        << "\",\"turn_deg\":" << r.turn_deg << ",\"geometry_refused\":" <<
      (r.geometry_refused ? "true" : "false")
        << ",\"refusal\":\"" << json_escape(r.refusal) << "\",\"spot\":[" << r.spot_x << "," <<
      r.spot_y
        << "],\"margin_m\":" << r.margin_m << ",\"spots_tried\":" << r.spots_tried
        << ",\"declined_spots\":" << r.declined_spots << ",\"complete\":" <<
      (r.complete ? "true" : "false")
        << ",\"failed_leg\":\"" << json_escape(r.failed_leg) << "\",\"legs\":[";
    for (std::size_t i = 0; i < r.legs.size(); ++i) {
      const auto & l = r.legs[i];
      out << (i ? "," : "") << "{\"label\":\"" << json_escape(l.label) << "\",\"outcome\":\"" <<
        l.outcome
          << "\",\"detail\":\"" << json_escape(l.detail) << "\",\"s\":" << l.seconds
          << ",\"checked\":" << (l.checked ? "true" : "false") << ",\"valid\":" <<
        (l.valid ? "true" : "false")
          << ",\"contacts\":" << l.contacts << "}";
    }
    out << "]}";
    return out.str();
  }

  [[nodiscard]] MotionCompletion run_motion(MotionGoal goal)
  {
    auto promise = std::make_shared<std::promise<MotionCompletion>>();
    auto future = promise->get_future();
    const auto sent = motion_->submit(
      OperationCorrelation{1, ++operation_}, std::move(goal),
      [promise](MotionCompletion completion) {promise->set_value(std::move(completion));});
    if (!sent) {
      MotionCompletion refused;
      refused.outcome = MotionOutcome::kUnavailable;
      refused.detail = "submission refused: " + sent.detail;
      return refused;
    }
    if (future.wait_for(300s) != std::future_status::ready) {
      motion_->cancel();
      future.wait_for(30s);
      MotionCompletion timed_out;
      timed_out.outcome = MotionOutcome::kTimedOut;
      timed_out.detail = "gate wait expired";
      return timed_out;
    }
    return future.get();
  }

  // After a held leg: the state must be valid in move_group's scene (attached product included).
  void check_validity(LegRecord & leg)
  {
    auto request = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    request->robot_state.joint_state = fake_->state();
    request->robot_state.is_diff = true;
    request->group_name = "manipulator";
    auto future = validity_client_->async_send_request(request);
    leg.checked = true;
    if (future.wait_for(5s) != std::future_status::ready) {
      leg.valid = false;
      leg.detail += " [validity check timed out]";
      return;
    }
    const auto response = future.get();
    leg.valid = response->valid;
    leg.contacts = response->contacts.size();
    if (!response->valid) {
      std::ostringstream out;
      out << " [state invalid:";
      for (const auto & c : response->contacts) {
        out << " " << c.contact_body_1 << "/" << c.contact_body_2;
      }
      out << "]";
      leg.detail += out.str();
    }
  }

  struct Rig
  {
    RunRecord & record;
    Eigen::Isometry3d tool0_from_center;
    double open_joint{0.0};
    double hold_joint{0.0};
    Eigen::Isometry3d world_from_product;
    geometry_msgs::msg::Pose parent_from_product;
    moveit_msgs::msg::AttachedCollisionObject attached;
    std::string product_id;
    std::string source;
    std::string product_geometry;
    Eigen::Vector2d final_product_xy{Eigen::Vector2d::Zero()};
    bool attached_now{false};
  };

  // Why a straight leg stopped short: the same line planned with collision checking off. Complete
  // without collisions means the stop was a collision; incomplete means no IK along the line.
  std::string diagnose_linear(const Eigen::Isometry3d & target)
  {
    auto request = std::make_shared<moveit_msgs::srv::GetCartesianPath::Request>();
    request->start_state.joint_state = fake_->state();
    request->start_state.is_diff = true;
    request->group_name = "manipulator";
    request->link_name = "tool0";
    request->header.frame_id = "world";
    request->waypoints.push_back(tf2::toMsg(target));
    request->max_step = 0.005;
    request->jump_threshold = 0.0;
    request->avoid_collisions = false;
    auto future = cartesian_client_->async_send_request(request);
    if (future.wait_for(20s) != std::future_status::ready) {return "diagnosis timed out";}
    const auto response = future.get();
    std::ostringstream out;
    out << "without collision checking the line reaches " << 100.0 * response->fraction << " %";
    // The first state of that unconstrained line that move_group's scene calls invalid, and why.
    const auto & points = response->solution.joint_trajectory.points;
    const auto & names = response->solution.joint_trajectory.joint_names;
    for (std::size_t k = 0; k < points.size(); ++k) {
      auto check = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
      check->robot_state.joint_state = fake_->state();
      for (std::size_t j = 0; j < names.size() && j < points[k].positions.size(); ++j) {
        for (std::size_t i = 0; i < check->robot_state.joint_state.name.size(); ++i) {
          if (check->robot_state.joint_state.name[i] == names[j]) {
            check->robot_state.joint_state.position[i] = points[k].positions[j];
          }
        }
      }
      check->robot_state.is_diff = true;
      check->group_name = "manipulator";
      auto answer = validity_client_->async_send_request(check);
      if (answer.wait_for(5s) != std::future_status::ready) {break;}
      const auto verdict = answer.get();
      if (!verdict->valid) {
        out << "; first invalid state " << k << "/" << points.size() << ":";
        for (std::size_t c = 0; c < verdict->contacts.size() && c < 4U; ++c) {
          out << " [" << verdict->contacts[c].contact_body_1 << " x " <<
            verdict->contacts[c].contact_body_2 << "]";
        }
        break;
      }
    }
    return out.str();
  }

  bool leg(
    Rig & rig, const std::string & label, const Eigen::Isometry3d & target, MotionPathKind kind,
    bool held, bool check, const std::optional<MotionGoal> & prepared = std::nullopt)
  {
    MotionGoal goal = prepared ? *prepared : MotionGoal{};
    goal.planning_frame_from_tool0 = target;
    goal.path = kind;
    goal.planning_time = planning_time_;
    goal.label = label;
    if (held) {goal.maximum_tool0_x_axis_tilt_rad = kHeldProductMaximumUprightTiltRad;}
    const auto started = std::chrono::steady_clock::now();
    const auto completion = run_motion(std::move(goal));
    LegRecord record;
    record.label = label;
    record.outcome = motion_outcome_name(completion.outcome);
    record.detail = completion.detail;
    record.seconds = std::chrono::duration<double>(
      std::chrono::steady_clock::now() -
      started).count();
    const bool ok = completion.outcome == MotionOutcome::kSucceeded;
    if (ok && check) {
      std::this_thread::sleep_for(150ms);
      check_validity(record);
    }
    rig.record.legs.push_back(record);
    if (!ok) {
      if (kind == MotionPathKind::kLinear) {record.detail += " | " + diagnose_linear(target);}
      rig.record.legs.back() = record;
      rig.record.failed_leg = label + ": " + record.outcome + " " + record.detail.substr(
        0,
        90) + " | " +
        (kind ==
        MotionPathKind::kLinear ? record.detail.substr(
          record.detail.rfind('|') +
          2) : std::string());
      return false;
    }
    if (check && !record.valid) {
      rig.record.failed_leg = label + ": CONTACT " + record.detail.substr(0, 160);
      return false;
    }
    return true;
  }

  bool attach(Rig & rig, const Eigen::Isometry3d & world_from_tool0)
  {
    const auto geometry = catalog_->entries().find(rig.product_geometry);
    auto object = make_product_collision_object(
      1U, "world", rig.world_from_product,
      geometry->second);
    if (!object) {rig.record.failed_leg = "attach: " + object.error().detail; return false;}
    auto carried = object.value();
    carried.operation = moveit_msgs::msg::CollisionObject::ADD;
    {
      // The tracked object replaces the declared seed, as the projector does.
      moveit_msgs::msg::PlanningScene removal;
      moveit_msgs::msg::CollisionObject gone;
      gone.header.frame_id = "world";
      gone.id = declared_ids_[rig.source];
      gone.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      removal.world.collision_objects.push_back(gone);
      if (!apply_scene(removal)) {
        rig.record.failed_leg = "attach: the declared seed could not be removed"; return false;
      }
      tracked_ids_.erase(gone.id);
    }
    carried.primitives.front().dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT] -=
      2.0 * kSettleClearance;
    const Eigen::Isometry3d parent_from_product = world_from_tool0.inverse() *
      rig.world_from_product;
    rig.parent_from_product = tf2::toMsg(parent_from_product);
    auto diff = build_world_to_attached_diff(
      carried, "gripper", {"gripper", "left_finger", "right_finger"}, rig.parent_from_product);
    if (!diff) {rig.record.failed_leg = "attach diff: " + diff.error().detail; return false;}
    rig.attached = diff.value().expected_attached_object;
    // The world holds no tracked copy here, so the diff's world removal has nothing to remove.
    diff.value().diff.world.collision_objects.clear();
    attached_ids_.insert(rig.attached.object.id);
    (void)apply_scene(diff.value().diff);
    rig.attached_now = is_attached(rig.attached.object.id);
    if (!rig.attached_now) {rig.record.failed_leg = "attach: the scene refused the diff";}
    return rig.attached_now;
  }

  bool detach(Rig & rig, const Eigen::Isometry3d & world_from_tool0)
  {
    Eigen::Isometry3d parent_from_product;
    tf2::fromMsg(rig.parent_from_product, parent_from_product);
    const Eigen::Isometry3d product = world_from_tool0 * parent_from_product;
    auto diff = build_attached_to_world_diff(rig.attached, "world", tf2::toMsg(product));
    if (!diff) {rig.record.failed_leg = "detach diff: " + diff.error().detail; return false;}
    rig.attached_now = false;
    tracked_ids_.insert(rig.attached.object.id);
    rig.final_product_xy = product.translation().head<2>();
    (void)apply_scene(diff.value().diff);
    if (is_attached(rig.attached.object.id)) {
      rig.record.failed_leg = "detach: the product is still attached";
      return false;
    }
    return true;
  }

  RunRecord run_cycle(
    int seed, const ScenarioProduct & product, const std::string & mode,
    double turn_deg)
  {
    RunRecord record;
    record.seed = seed;
    record.product = product.source;
    record.mode = mode;
    record.turn_deg = turn_deg;
    const double turn_rad = turn_deg * kPi / 180.0;

    // Geometry: the grasp of a front product and the staging spot.
    const Eigen::Isometry3d & tool0_from_center = gripper_.tool0_from_grasp_center;
    Eigen::Isometry3d center = Eigen::Isometry3d::Identity();
    const Eigen::Vector3d approach(0.0, -1.0, 0.0);
    // The grasp generator's rule: the centre is max(0.111, height - 0.08) above the product's base.
    const auto geometry_entry = catalog_->entries().find(product.geometry_key);
    const double height =
      geometry_entry->second.primitive.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT];
    center.translation() = Eigen::Vector3d(
      product.pose.translation().x(), product.pose.translation().y(),
      kTraySurfaceZ + std::max(kGraspHeightAboveBase, height - 0.08));
    center.linear().col(0) = Eigen::Vector3d::UnitZ();
    center.linear().col(1) = approach.cross(Eigen::Vector3d::UnitZ());
    center.linear().col(2) = approach;
    const Eigen::Isometry3d grasp = center * tool0_from_center.inverse();

    std::vector<TrayFootprint> others;
    for (const auto & p : scene_) {
      if (p.source == product.source || p.source.find("stock_") == std::string::npos) {continue;}
      if (hidden_.count(p.source) != 0U) {continue;}
      others.push_back(TrayFootprint{p.source, p.pose.translation().head<2>(), p.radius});
    }
    Eigen::AlignedBox2d bounds;
    for (int corner = 0; corner < 8; ++corner) {
      const Eigen::Vector3d p = world_from_shelf_ * workcell_.stock_region_in_shelf.corner(
        static_cast<Eigen::AlignedBox3d::CornerType>(corner));
      bounds.extend(Eigen::Vector2d(p.x(), p.y()));
    }
    StagingConfig config;
    config.candidate_count = std::max<std::size_t>(spot_candidates_, 1U);
    std::optional<StagingPoses> poses;
    std::vector<StagingPoses> candidates;
    if (pad_ || forced_spot_) {
      // A dedicated pad: free area beside the tray, on the side the turn swings the approach toward; or the spot a
      // simulator run chose (replay), with the aisle line this scene's products give.
      const Eigen::Vector2d spot = forced_spot_ ? *forced_spot_ :
        Eigen::Vector2d(turn_deg > 0.0 ? -0.95 : 0.95, -0.80);
      double aisle_t = product.pose.translation().y() + config.minimum_retract_m;
      for (const auto & o : others) {
        aisle_t = std::max(
          aisle_t,
          o.center.y() + o.radius_m + std::max(
            config.base.finger_half_length_m,
            product.radius + config.carry_gap_m) +
          config.aisle_clearance_m);
      }
      poses = build_staging_poses(grasp, tool0_from_center, spot, aisle_t, turn_rad, config);
      record.margin_m = 0.0;
      if (poses) {candidates.push_back(*poses);}
      if (forced_spot_ && spot_candidates_ > 1U) {
        // The simulator's spot first, then the alternatives this scene's search ranks.
        const auto more = choose_staging_spot(
          grasp, tool0_from_center, turn_rad, product.radius,
          others, bounds, config);
        for (const auto & alternative : more.ranked) {
          if ((alternative.spot_xy - spot).norm() >= config.candidate_separation_m &&
            candidates.size() < spot_candidates_)
          {
            candidates.push_back(alternative.poses);
          }
        }
      }
    } else {
      const auto search = choose_staging_spot(
        grasp, tool0_from_center, turn_rad, product.radius,
        spot_ignores_others_ ? std::vector<TrayFootprint>{} : others, bounds, config);
      if (!search.choice) {
        record.geometry_refused = true;
        record.refusal = search.refusal_detail;
        return record;
      }
      poses = search.choice->poses;
      record.margin_m = search.choice->margin_m;
      for (const auto & ranked : search.ranked) {candidates.push_back(ranked.poses);}
    }
    if (!poses) {
      record.geometry_refused = true;
      record.refusal = "poses not buildable";
      return record;
    }
    record.spot_x = poses->spot_xy.x();
    record.spot_y = poses->spot_xy.y();

    // Jaw apertures as the grasp generator derives them.
    const double diameter = 2.0 * product.radius;
    const double inner = gripper_.jaw.inner_gap_at_zero_m;
    Rig rig{record, tool0_from_center};
    rig.open_joint = 0.5 * (diameter + 2.0 * gripper_.open_clearance_per_side_m - inner);
    rig.hold_joint = 0.5 * (diameter + 2.0 * gripper_.hold_clearance_per_side_m - inner);
    rig.world_from_product = product.pose;
    rig.source = product.source;
    rig.product_geometry = product.geometry_key;

    fake_->reset();
    moved_source_ = product.source;
    if (!reset_scene()) {
      record.failed_leg = "scene reset failed";
      return record;
    }
    std::this_thread::sleep_for(1500ms);

    // Pre-grasp with the continuations of do_pregrasp, at each ranked spot until one has an IK branch.
    for (std::size_t candidate_index = 0U;
      candidate_index < std::max<std::size_t>(candidates.size(), 1U);
      ++candidate_index)
    {
      if (!candidates.empty()) {
        poses = candidates[candidate_index];
        record.spot_x = poses->spot_xy.x();
        record.spot_y = poses->spot_xy.y();
      }
      ++record.spots_tried;
      MotionGoal pre;
      Eigen::Isometry3d pregrasp = grasp;
      pregrasp.translation() -= kPregraspDistance * approach;
      pre.reset_planning_interface_before_plan = true;
      pre.required_linear_continuation_pose = grasp;
      pre.required_linear_continuation_gripper_joint_position_m = rig.open_joint;
      pre.required_linear_continuation_vertical_margin_m = 0.005;
      pre.required_postcontinuation_linear_retract_pose = poses->lift;
      pre.required_postcontinuation_linear_egress_pose = poses->retract;
      pre.required_postcontinuation_gripper_joint_position_m = rig.hold_joint;
      if (chain_turn_) {
        // CMB-117B repeat: the same IK branch must also carry the slide, advance, every turn leg and
        // the set-down (the legs the first gate showed failing on the forearm x gripper pair).
        pre.required_postcontinuation_extra_poses = {poses->slide, poses->advance};
        const std::size_t chain_legs = static_cast<std::size_t>(std::ceil(
            std::abs(turn_deg) /
            kTurnLegDeg - 1e-9));
        for (std::size_t k = 0; k < chain_legs; ++k) {
          const auto turn_pose = staging_turn_pose(
            grasp, tool0_from_center, *poses, turn_rad,
            static_cast<double>(k + 1U) / static_cast<double>(chain_legs));
          if (!turn_pose) {
            record.failed_leg = "chain: turn pose not buildable"; return finish(rig);
          }
          pre.required_postcontinuation_extra_poses.push_back(*turn_pose);
        }
        pre.required_postcontinuation_extra_poses.push_back(poses->descended);
        if (retreat_in_chain_) {
          pre.required_postcontinuation_extra_poses.push_back(poses->retreat);
        }
        if (chain_upto_ >= 0 &&
          static_cast<std::size_t>(chain_upto_) < pre.required_postcontinuation_extra_poses.size())
        {
          pre.required_postcontinuation_extra_poses.resize(static_cast<std::size_t>(chain_upto_));
        }
      }
      pre.free_space_plan_candidates = 4U;
      pre.continuation_ik_attempts = ik_attempts_;
      if (rail_limit_m_ > 0.0) {
        const double gx = grasp.translation().x();
        const double sx = poses->spot_xy.x();
        pre.continuation_rail_seed_m = (rail_mode_ ==
          1 ? sx : (rail_mode_ == 2 ? 0.5 * (gx + sx) : gx)) + rail_offset_m_;
        pre.continuation_rail_limit_m = rail_limit_m_;
      }
      if (!leg(rig, "pre_grasp", pregrasp, MotionPathKind::kFreeSpace, false, false, pre)) {
        // No IK branch proves the chain of this spot: nothing moved; try the next ranked spot.
        const bool no_branch = rig.record.failed_leg.find("none was retained") != std::string::npos;
        if (no_branch && candidate_index + 1U < candidates.size()) {
          ++record.declined_spots;
          rig.record.legs.clear();
          rig.record.failed_leg.clear();
          continue;
        }
        return finish(rig);
      }
      break;
    }
    fake_->set_fingers(rig.open_joint);
    std::this_thread::sleep_for(300ms);
    if (!leg(rig, "approach", grasp, MotionPathKind::kLinear, false, false)) {return finish(rig);}
    fake_->set_fingers(rig.hold_joint);
    std::this_thread::sleep_for(300ms);
    if (!attach(rig, grasp)) {
      return finish(rig);
    }
    std::this_thread::sleep_for(500ms);
    for (const auto & [label, pose] : std::vector<std::pair<std::string, Eigen::Isometry3d>>{
          {"lift", poses->lift}, {"retract", poses->retract}, {"slide", poses->slide},
          {"advance", poses->advance}})
    {
      if (!leg(rig, label, pose, MotionPathKind::kLinear, true, true)) {return finish(rig);}
    }
    const std::size_t legs = static_cast<std::size_t>(std::ceil(
        std::abs(turn_deg) / kTurnLegDeg -
        1e-9));
    Eigen::Isometry3d here = poses->advance;
    for (std::size_t k = 0; k < legs; ++k) {
      const auto pose = staging_turn_pose(
        grasp, tool0_from_center, *poses, turn_rad,
        static_cast<double>(k + 1U) / static_cast<double>(legs));
      if (!pose || !leg(
          rig, "turn_" + std::to_string(k + 1U), *pose, MotionPathKind::kLinear, true,
          true))
      {
        return finish(rig);
      }
      here = *pose;
    }
    if (mode == "ladder") {
      // The failure ladder from the turned state: un-turn, back along the carry, down, release, retreat.
      for (std::size_t k = legs; k-- > 0; ) {
        const auto pose = k ==
          0U ? std::optional<Eigen::Isometry3d>(poses->advance) : staging_turn_pose(
          grasp, tool0_from_center, *poses, turn_rad,
          static_cast<double>(k) / static_cast<double>(legs));
        if (!pose || !leg(
            rig, "unturn_" + std::to_string(legs - k), *pose, MotionPathKind::kLinear,
            true, true))
        {
          return finish(rig);
        }
      }
      for (const auto & [label, pose] : std::vector<std::pair<std::string, Eigen::Isometry3d>>{
            {"back_slide", poses->slide}, {"back_retract", poses->retract},
            {"back_lift", poses->lift},
            {"return_descend", poses->return_descended}})
      {
        if (!leg(rig, label, pose, MotionPathKind::kLinear, true, true)) {return finish(rig);}
      }
      fake_->set_fingers(gripper_.maximum_open_target_m);
      if (!detach(rig, poses->return_descended)) {
        return finish(rig);
      }
      std::this_thread::sleep_for(500ms);
      Eigen::Isometry3d back = poses->return_descended;
      back.translation() -= kReturnRetreat * approach;
      if (!leg(rig, "return_retreat", back, MotionPathKind::kLinear, false, false)) {
        return finish(rig);
      }
      const double home_error = (rig.final_product_xy -
        product.pose.translation().head<2>()).norm();
      if (home_error > 0.005) {
        record.failed_leg = "product not back at its original pose: " + std::to_string(home_error);
        return finish(rig);
      }
      record.complete = true;
      return finish(rig);
    }
    if (!leg(rig, "descend", poses->descended, MotionPathKind::kLinear, true, true)) {
      return finish(rig);
    }
    fake_->set_fingers(gripper_.maximum_open_target_m);
    if (!detach(rig, poses->descended)) {
      return finish(rig);
    }
    std::this_thread::sleep_for(500ms);
    if (!leg(rig, "retreat_back", poses->retreat, MotionPathKind::kLinear, false, false)) {
      return finish(rig);
    }
    record.complete = true;
    return finish(rig);
  }

  RunRecord finish(Rig & rig) {return rig.record;}

  rclcpp::Node::SharedPtr node_;
  std::string scenario_dir_;
  std::string out_path_;
  std::vector<int64_t> seeds_;
  std::vector<std::string> modes_;
  int products_per_scene_{3};
  bool pad_{false};
  double turn_bound_deg_{90.0};
  bool chain_turn_{true};
  bool retreat_in_chain_{true};
  int chain_upto_{-1};
  std::size_t ik_attempts_{0U};
  double rail_limit_m_{0.0};
  double rail_offset_m_{0.0};
  std::size_t spot_candidates_{1U};
  double inflate_m_{0.0};  // clearance probe: every other product's cylinder radius grows by this much in the planning scene
  std::string moved_source_;
  std::vector<std::string> inflate_only_;  // empty: every other product
  bool spot_ignores_others_{false};  // the spot search sees no neighbours (what the node saw when nothing was fresh)
  int rail_mode_{0};  // 0 seed at the grasp x, 1 at the spot x, 2 midway
  std::vector<std::string> replay_cases_;
  std::optional<Eigen::Vector2d> forced_spot_;
  std::set<std::string> hidden_;  // products the spot search does not see (the node ignores stale neighbours)
  int repeats_{1};
  std::string only_product_;
  std::string workcell_description_;
  std::chrono::milliseconds planning_time_{20000};
  std::unique_ptr<ProductCollisionCatalog> catalog_;
  WorkcellManipulationGeometry workcell_;
  GripperStagingGeometry gripper_;
  Eigen::Isometry3d world_from_shelf_{Eigen::Isometry3d::Identity()};
  std::vector<ScenarioProduct> scene_;
  std::set<std::string> tracked_ids_;
  std::set<std::string> attached_ids_;
  std::map<std::string, std::string> declared_ids_;
  std::unique_ptr<FakeRobot> fake_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_client_;
  rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr validity_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  rclcpp::Client<moveit_msgs::srv::GetCartesianPath>::SharedPtr cartesian_client_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spinner_;
  std::unique_ptr<MoveItMotionPort> motion_;
  std::atomic<std::uint64_t> operation_{0};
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
    restocker_task_executor::Gate gate(options);
    status = gate.run();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("staging_gate"), "staging_gate failed: %s", error.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
