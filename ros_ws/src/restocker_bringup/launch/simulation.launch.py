# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Public composition root for the Gazebo and ros2_control simulation."""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    LaunchConfiguration,
    OrSubstitution,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _repository_script(name: str) -> str:
    """Find the checkout's scripts/<name> from this launch file (source or install tree)."""
    for parent in Path(__file__).resolve().parents:
        candidate = parent / "scripts" / name
        if candidate.is_file():
            return str(candidate)
    return name


def _sidecar_dir() -> str:
    return os.environ.get(
        "RESTOCKER_SIDECAR_DIR",
        str(Path.home() / ".local" / "share" / "restocker" / "identity-sidecar"),
    )


def generate_launch_description() -> LaunchDescription:
    """Forward the stable public arguments to the simulator-owned launch."""
    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")
    controller_timeout = LaunchConfiguration("controller_timeout")
    scenario_config = LaunchConfiguration("scenario_config")
    scenario_seed = LaunchConfiguration("scenario_seed")
    product_catalog = LaunchConfiguration("product_catalog")
    workcell_geometry = LaunchConfiguration("workcell_geometry")
    lane_semantics = LaunchConfiguration("lane_semantics")
    lane_policy_state = LaunchConfiguration("lane_policy_state")
    placement_require_column_growth = LaunchConfiguration("placement_require_column_growth")
    spawn_scenario = LaunchConfiguration("spawn_scenario")
    ground_truth = LaunchConfiguration("ground_truth")
    ground_truth_object_topic = LaunchConfiguration("object_observation_topic")
    lane_observation_topic = LaunchConfiguration("lane_observation_topic")
    lane_evidence_validity_ms = LaunchConfiguration("lane_evidence_validity_ms")
    maximum_observation_age_ms = LaunchConfiguration("maximum_observation_age_ms")
    cameras = LaunchConfiguration("cameras")
    # Without the camera nothing produces /perception/object_observations (ground truth publishes
    # elsewhere), so a composition with cameras off runs no perception.
    perception = AndSubstitution(LaunchConfiguration("cameras"), LaunchConfiguration("perception"))
    perception_config = PathJoinSubstitution(
        [FindPackageShare("restocker_perception"), "config", "overhead_rgbd_perception.yaml"]
    )
    # The lane producer and its evaluator both need the wrist renderer, so the gate is the
    # conjunction.
    lane_survey = AndSubstitution(
        LaunchConfiguration("wrist_camera"), LaunchConfiguration("lane_survey")
    )
    lane_survey_config = PathJoinSubstitution(
        [FindPackageShare("restocker_perception"), "config", "lane_survey.yaml"]
    )
    # Wrist tray overview / confirm reuse perception_node with their own parameter file. Off by
    # default and gated on the wrist renderer. The overview duty publishes candidates on
    # /perception/tray_candidates, which the world state never ingests, so it cannot collide
    # with ground truth; only the confirm duty publishes on the admitted object topic, so
    # turning it on also needs object_observation_topic moved.
    tray_overview_perception = AndSubstitution(
        LaunchConfiguration("wrist_camera"), LaunchConfiguration("tray_overview_perception")
    )
    tray_confirm_perception = AndSubstitution(
        LaunchConfiguration("wrist_camera"), LaunchConfiguration("tray_confirm_perception")
    )
    # CMB-117: who labels the tray. `class` is the legacy colour-gated C++ duties (one SKU per
    # class); `learned` is the depth-proposal duty with identity-ladder verdicts; `ground_truth` is
    # the same duty with the simulator's SKU. Either non-class source replaces both C++ duties.
    identity_source = LaunchConfiguration("identity_source")
    identity_is_class = PythonExpression(["'", identity_source, "' == 'class'"])
    identity_is_learned = PythonExpression(["'", identity_source, "' == 'learned'"])
    identity_is_named = PythonExpression(["'", identity_source, "' != 'class'"])
    tray_overview_perception = AndSubstitution(tray_overview_perception, identity_is_class)
    tray_confirm_perception = AndSubstitution(tray_confirm_perception, identity_is_class)
    learned_tray_active = AndSubstitution(
        AndSubstitution(
            LaunchConfiguration("wrist_camera"),
            OrSubstitution(
                LaunchConfiguration("tray_overview_perception"),
                LaunchConfiguration("tray_confirm_perception"),
            ),
        ),
        identity_is_named,
    )
    identity_backend = LaunchConfiguration("identity_backend")
    learned_active = AndSubstitution(learned_tray_active, identity_is_learned)
    learned_sidecar_active = AndSubstitution(
        learned_active, PythonExpression(["'", identity_backend, "' == 'siglip2'"])
    )
    scripted_identify_active = AndSubstitution(
        learned_active, PythonExpression(["'", identity_backend, "' == 'scripted'"])
    )
    tray_perception_active = OrSubstitution(tray_overview_perception, tray_confirm_perception)
    tray_perception_config = PathJoinSubstitution(
        [FindPackageShare("restocker_perception"), "config", "wrist_tray_perception.yaml"]
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("restocker_gazebo"), "launch", "simulation.launch.py"]
            )
        ),
        launch_arguments={
            "gui": gui,
            "world": world,
            "controller_timeout": controller_timeout,
            "scenario_config": scenario_config,
            "scenario_seed": scenario_seed,
            "product_catalog": product_catalog,
            "workcell_geometry": workcell_geometry,
            "spawn_scenario": spawn_scenario,
            "bundle_scenario": LaunchConfiguration("bundle_scenario"),
            "scene_materials": LaunchConfiguration("scene_materials"),
            "ground_truth": ground_truth,
            "cameras": cameras,
            "wrist_camera": LaunchConfiguration("wrist_camera"),
            "object_observation_topic": ground_truth_object_topic,
        }.items(),
    )
    world_state = Node(
        package="restocker_world_state",
        executable="world_state_node",
        name="world_state",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "lane_semantics_config": lane_semantics,
                # Durable desired-stocking document; repoint it alongside lane_semantics so a
                # saved intent for one policy never overlays another.
                "lane_policy_state": lane_policy_state,
                "workcell_geometry": workcell_geometry,
                # Lane depth that one more of each catalogued product costs.
                "product_catalog": product_catalog,
                # Camera confidence is the posterior that a blob is its classified product: 0.71 to
                # 0.86 on this cell's three products (floor set by the translucent small bottle).
                # 0.60 is below every valid observation and above 0.50, the score of a blob on the
                # colour acceptance boundary. Simulator ground truth publishes 1.0 and would pass
                # the node's 0.99 default. Not the only gate: the geometric fit in
                # restocker_perception yields no observation at all for a bad fit.
                "minimum_confidence": 0.60,
                # Simulator ground truth by default. The camera-derived producer publishes on
                # /perception/lane_observations so the two can be compared without changing the
                # executor's evidence.
                "lane_observation_topic": lane_observation_topic,
                "lane_evidence_validity_ms": ParameterValue(
                    lane_evidence_validity_ms, value_type=int
                ),
                "maximum_observation_age_ms": ParameterValue(
                    maximum_observation_age_ms, value_type=int
                ),
                "placement_require_column_growth": ParameterValue(
                    placement_require_column_growth, value_type=bool
                ),
            }
        ],
    )
    # UDP-only for this subscriber, paired with the same opt-in on the clock-bridge publisher in
    # restocker_gazebo's simulation.launch: Fast DDS shared-memory port files are not
    # domain-scoped, and the measured cross-domain init failures landed on both ends of the
    # /clock hop (bridge publisher and this world-state subscriber). Camera bridges and image
    # topics keep shared memory — lease-wide UDP was tried and the first wave running it
    # produced jam-class controller aborts no shared-memory wave had shown (see
    # scripts/domain_isolation.py).
    world_state = GroupAction(
        [
            SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
            world_state,
        ]
    )
    # Camera-derived lane producer: one acquisition per request, on the topic the world state can
    # ingest via lane_observation_topic. It does not move the arm; restocker_task_executor's
    # lane_survey_node aims the camera and calls this node's service.
    lane_observation_node = Node(
        package="restocker_perception",
        executable="lane_observation_node",
        name="lane_observation",
        output="screen",
        parameters=[
            lane_survey_config,
            {"use_sim_time": True, "workcell_geometry": workcell_geometry},
        ],
        condition=IfCondition(lane_survey),
    )
    # Lane stock estimator (CMB-114): reads the LaneObservation above plus the wrist frames and
    # publishes LaneStock. Nothing consumes it yet, so it is off by default.
    # CMB-117: with identity_source:=learned the lane stock, the inventory and the stock bridge run
    # with the sensor path (the lane stock without an identity channel on the faces: counts only,
    # the configuration it was measured in as the abstain arm).
    lane_stock = AndSubstitution(
        lane_survey, OrSubstitution(LaunchConfiguration("lane_stock"), identity_is_learned)
    )
    lane_stock_node = Node(
        package="restocker_perception",
        executable="lane_stock_node",
        name="lane_stock",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "config_path": PathJoinSubstitution(
                    [FindPackageShare("restocker_perception"), "config", "lane_stock.yaml"]
                ),
            }
        ],
        condition=IfCondition(lane_stock),
    )
    # Inventory (CMB-115): aggregates LaneStock and the world state's tray into
    # /perception/inventory and serves /query_inventory. Reads only; nothing consumes it yet, so it
    # is off by default.
    inventory_node = Node(
        package="restocker_perception",
        executable="inventory_node",
        name="inventory",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(
            OrSubstitution(LaunchConfiguration("inventory"), identity_is_learned)
        ),
    )
    # Lane stock may only invalidate lane evidence (never the ledger); see restocker_perception.
    stock_bridge_node = Node(
        package="restocker_perception",
        executable="stock_bridge_node",
        name="stock_bridge",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(lane_stock),
    )
    # Evaluation only: the sole subscriber to both lane topics, publishes nothing the execution
    # path reads.
    lane_depth_error_evaluator = Node(
        package="restocker_perception",
        executable="lane_depth_error_evaluator_node",
        name="lane_depth_error_evaluator",
        output="screen",
        parameters=[lane_survey_config, {"use_sim_time": True}],
        condition=IfCondition(lane_survey),
    )
    # The producer of /perception/object_observations (ground truth publishes elsewhere): what the
    # world state ingests and the executor plans against.
    perception_node = Node(
        package="restocker_perception",
        executable="perception_node",
        name="perception",
        output="screen",
        parameters=[
            perception_config,
            {
                "use_sim_time": True,
                # Names come from the scenario inventory: the simulated attachment adapter resolves
                # a reserved source identity through an immutable scenario mapping, and a camera
                # cannot see a model name.
                "object_manifest_path": scenario_config,
            },
        ],
        condition=IfCondition(perception),
    )
    # Tray overview duty: same node binary, wrist topics, tray-elevation parameters.
    tray_overview_perception_node = Node(
        package="restocker_perception",
        executable="perception_node",
        name="tray_overview_perception",
        output="screen",
        parameters=[
            tray_perception_config,
            {
                "use_sim_time": True,
                "object_manifest_path": scenario_config,
            },
        ],
        condition=IfCondition(tray_overview_perception),
    )
    # Tray confirm duty: closer depth band and a higher pixel floor, same elevation.
    tray_confirm_perception_node = Node(
        package="restocker_perception",
        executable="perception_node",
        name="tray_confirm_perception",
        output="screen",
        parameters=[
            tray_perception_config,
            {
                "use_sim_time": True,
                "object_manifest_path": scenario_config,
            },
        ],
        condition=IfCondition(tray_confirm_perception),
    )
    # CMB-117: both tray duties on depth proposals, named by the identity ladder (learned) or by
    # the manifest (ground_truth). Publishes the same two topics under the same backend names.
    learned_tray_perception_node = Node(
        package="restocker_perception",
        executable="learned_tray_perception_node",
        name="learned_tray_perception",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "identity_source": identity_source,
                "object_manifest_path": scenario_config,
                "sku_map_path": LaunchConfiguration("sku_map_path"),
                "crop_dump_dir": LaunchConfiguration("identity_crop_dump_dir"),
                "station_dump_dir": LaunchConfiguration("identity_station_dump_dir"),
            }
        ],
        condition=IfCondition(learned_tray_active),
    )
    # The identity sidecar: the ladder service in its own environment (torch, OCR), so a crash
    # there cannot take the perception node down. It refuses to start, naming what is missing,
    # when the environment was not set up (scripts/setup_identity_sidecar.bash); the composition
    # then shuts down instead of idling on UNKNOWN.
    identity_sidecar = ExecuteProcess(
        cmd=[_repository_script("run_identity_sidecar.bash")],
        name="identity_sidecar",
        output="screen",
        condition=IfCondition(learned_sidecar_active),
        on_exit=Shutdown(reason="the identity sidecar exited"),
    )
    # Wiring tests only: /identify_object answered from the manifest (not an identity channel), so
    # the default suite can run the learned composition without torch.
    scripted_identify = Node(
        package="restocker_perception",
        executable="scripted_identify_node",
        name="identify_object",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "object_manifest_path": scenario_config,
                "sku_map_path": LaunchConfiguration("sku_map_path"),
                "left_to_human": ParameterValue(
                    LaunchConfiguration("scripted_left_to_human"), value_type=str
                ),
            }
        ],
        condition=IfCondition(scripted_identify_active),
    )
    # Evaluation only: the sole subscriber to the ground-truth topic. Do not enable overhead
    # perception and a tray duty together: both publish object observations and would start two
    # evaluators on the same sample topic.
    pose_error_evaluator = Node(
        package="restocker_perception",
        executable="pose_error_evaluator_node",
        name="pose_error_evaluator",
        output="screen",
        parameters=[perception_config, {"use_sim_time": True}],
        condition=IfCondition(perception),
    )
    tray_pose_error_evaluator = Node(
        package="restocker_perception",
        executable="pose_error_evaluator_node",
        name="tray_pose_error_evaluator",
        output="screen",
        parameters=[tray_perception_config, {"use_sim_time": True}],
        condition=IfCondition(tray_perception_active),
    )
    telemetry_adapter = Node(
        package="restocker_control",
        executable="joint_state_telemetry_adapter",
        name="joint_state_telemetry_adapter",
        output="screen",
        parameters=[{"use_sim_time": True}],
        on_exit=Shutdown(reason="controller telemetry adapter exited"),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gui", default_value="true", description="Start the Gazebo graphical client"
            ),
            DeclareLaunchArgument(
                "world",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("restocker_gazebo"), "worlds", "restocking.sdf"]
                ),
                description="Absolute SDF world path",
            ),
            DeclareLaunchArgument(
                "controller_timeout",
                default_value="30.0",
                description="Controller-manager and activation timeout in seconds",
            ),
            DeclareLaunchArgument(
                "scenario_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("restocker_gazebo"), "config", "baseline_products.yaml"]
                ),
                description="Validated workcell/product scenario YAML",
            ),
            DeclareLaunchArgument(
                "product_catalog",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("restocker_description"),
                        "config",
                        "product_collision_catalog.yaml",
                    ]
                ),
                description="Description-owned deterministic product collision catalog",
            ),
            DeclareLaunchArgument(
                "workcell_geometry",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("restocker_description"),
                        "config",
                        "workcell_geometry.yaml",
                    ]
                ),
                description="Description-owned surveyed workcell geometry",
            ),
            DeclareLaunchArgument(
                "lane_semantics",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("restocker_world_state"), "config", "baseline_lanes.yaml"]
                ),
                description="World-state-owned lane compatibility policy",
            ),
            DeclareLaunchArgument(
                "lane_policy_state",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("restocker_world_state"),
                        "config",
                        "lane_policy_state.yaml",
                    ]
                ),
                description=(
                    "Durable SetLanePolicy document; overlays lane_semantics at start-up. "
                    "Keep it paired with the lane_semantics it was written for"
                ),
            ),
            DeclareLaunchArgument(
                "placement_require_column_growth",
                default_value="true",
                description=(
                    "Placement proof selector: true proves a placement by post-release "
                    "column growth of one pitch less tolerance (Milestone 10 section 3, "
                    "works from camera lane geometry alone); false proves it by "
                    "post-release target identity instead (ground-truth producers)"
                ),
            ),
            DeclareLaunchArgument(
                "scenario_seed",
                default_value="fixed",
                description=(
                    "Scenario selection: 'fixed' spawns the configured products verbatim, "
                    "or an integer seed generates a repeatable randomized scenario"
                ),
            ),
            DeclareLaunchArgument("spawn_scenario", default_value="true"),
            DeclareLaunchArgument("bundle_scenario", default_value="false"),
            DeclareLaunchArgument("scene_materials", default_value=""),
            DeclareLaunchArgument("ground_truth", default_value="true"),
            DeclareLaunchArgument("cameras", default_value="true"),
            DeclareLaunchArgument("wrist_camera", default_value="true"),
            DeclareLaunchArgument(
                "object_observation_topic",
                default_value="/perception/object_observations",
                description=(
                    "Where simulator ground truth publishes object poses. It defaults to the "
                    "topic the world state ingests; move it to "
                    "/perception/ground_truth/object_observations, with perception:=true, to put "
                    "the camera in front of the executor instead"
                ),
            ),
            DeclareLaunchArgument(
                "lane_evidence_validity_ms",
                default_value="60000",
                description=(
                    "World-state validity horizon on a lane's depletion evidence, "
                    "milliseconds; baseline.launch.py feeds the same value to selection and "
                    "to the campaign's transfer-boundary re-check"
                ),
            ),
            DeclareLaunchArgument(
                "maximum_observation_age_ms",
                default_value="2000",
                description=(
                    "World-state age bound on the selected product's observation at "
                    "reservation, milliseconds; baseline.launch.py documents why "
                    "sensor-driven runs raise it"
                ),
            ),
            DeclareLaunchArgument(
                "perception",
                default_value="false",
                description=(
                    "Run the RGB-D perception pipeline that produces object observations, and the "
                    "evaluator that measures the translation error against simulator ground "
                    "truth. Off by default: what remains is motion execution under load, not a "
                    "perception boundary, and the backend estimates no orientation. "
                    "Turning it on also needs object_observation_topic "
                    "moved, or both would publish to the same topic"
                ),
            ),
            DeclareLaunchArgument(
                "lane_observation_topic",
                default_value="/perception/ground_truth/lane_observations",
                description=(
                    "Which lane-observation topic the world state ingests. Defaults to simulator "
                    "ground truth (continuous). The wrist camera survey publishes on "
                    "/perception/lane_observations for the lane-depth error evaluator; point "
                    "this there only when that producer is feeding the lanes selection needs"
                ),
            ),
            DeclareLaunchArgument(
                "lane_survey",
                default_value="true",
                description=(
                    "Run the wrist-camera lane depletion producer and the evaluator that measures "
                    "it against simulator ground truth. Needs wrist_camera. Publishes on "
                    "/perception/lane_observations; world state still defaults to ground truth "
                    "until that producer is selected via lane_observation_topic"
                ),
            ),
            DeclareLaunchArgument(
                "lane_stock",
                default_value="false",
                description=(
                    "Run the lane stock estimator (CMB-114) beside the wrist lane survey: it "
                    "publishes LaneStock on /perception/lane_stock from the survey's "
                    "/perception/lane_observations. Needs lane_survey. Nothing consumes it yet"
                ),
            ),
            DeclareLaunchArgument(
                "inventory",
                default_value="false",
                description=(
                    "Run the inventory (CMB-115): per-SKU totals, per-lane contents, observation "
                    "age and discrepancy against the world state, from /perception/lane_stock "
                    "(run lane_stock:=true for it). Publishes /perception/inventory and serves "
                    "/query_inventory (try: inventory_tool query --sku <SKU>). Nothing "
                    "consumes it yet"
                ),
            ),
            DeclareLaunchArgument(
                "tray_overview_perception",
                default_value="false",
                description=(
                    "Run ColourDepthBackend on the wrist camera with tray-overview parameters "
                    "(51-degree elevation, ~0.4-1.0 m range), publishing candidates on "
                    "/perception/tray_candidates — never on the world state's ingest topic. "
                    "Off by default. Needs wrist_camera"
                ),
            ),
            DeclareLaunchArgument(
                "tray_confirm_perception",
                default_value="false",
                description=(
                    "Run ColourDepthBackend on the wrist camera with tray-confirm parameters "
                    "(same elevation, 0.25-0.35 m standoff band) on "
                    "/perception/object_observations. Off by default. Needs wrist_camera and "
                    "object_observation_topic moved to ground truth, or the world state's "
                    "single-publisher pin refuses both"
                ),
            ),
            DeclareLaunchArgument(
                "identity_source",
                default_value="class",
                description=(
                    "Who labels the tray products (CMB-ADR-0023): `class` the legacy colour-gated "
                    "duties, one SKU per product class (fixtures with one SKU per class); "
                    "`learned` "
                    "depth proposals named by the identity ladder (needs the sidecar set up by "
                    "scripts/setup_identity_sidecar.bash; the composition stops without it); "
                    "`ground_truth` the same proposals with the simulator's SKU, to isolate the "
                    "ladder's cost"
                ),
            ),
            DeclareLaunchArgument(
                "sku_map_path",
                default_value=os.path.join(_sidecar_dir(), "sku_map.yaml"),
                description="{registry product id: lane SKU} for identity_source:=learned",
            ),
            DeclareLaunchArgument(
                "identity_backend",
                default_value="siglip2",
                description=(
                    "`siglip2` the real sidecar; `scripted` an identify_object answered from the "
                    "scenario manifest, for wiring tests only (it is not an identity channel)"
                ),
            ),
            DeclareLaunchArgument(
                "scripted_left_to_human",
                default_value="",
                description="scripted backend: one object handle it leaves to a human",
            ),
            DeclareLaunchArgument(
                "identity_crop_dump_dir",
                default_value="",
                description="Diagnostic: write each crop sent to the identity ladder here",
            ),
            DeclareLaunchArgument(
                "identity_station_dump_dir",
                default_value="",
                description=(
                    "Diagnostic (CMB-126 B14): write every station look's frame, crop and numbers "
                    "here (the learned duty's station_dump_dir). Off when empty"
                ),
            ),
            simulation,
            telemetry_adapter,
            world_state,
            perception_node,
            tray_overview_perception_node,
            tray_confirm_perception_node,
            learned_tray_perception_node,
            identity_sidecar,
            scripted_identify,
            pose_error_evaluator,
            tray_pose_error_evaluator,
            lane_observation_node,
            lane_stock_node,
            inventory_node,
            stock_bridge_node,
            lane_depth_error_evaluator,
        ]
    )
