# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Static wiring contract for the CMB-126 campaign divert (no ROS, no build).

The divert must exist only behind the launch/parameter switch: the campaign reads
``inspect_station`` (default false), calls the InspectOnStation action server from the
IDENTITY_UNRESOLVED refutation branch, and the baseline launch both starts the server and passes
the switch. This pins the wiring that a pure ledger test cannot see.
"""

from __future__ import annotations

import os
from pathlib import Path
import re

REPOSITORY_ROOT = Path(
    os.environ.get(
        "RESTOCKER_REPOSITORY_ROOT",
        Path(__file__).resolve().parents[4],
    )
)
CAMPAIGN = (
    REPOSITORY_ROOT
    / "ros_ws"
    / "src"
    / "restocker_task_executor"
    / "src"
    / "autonomous_restock_campaign_node.cpp"
)
CMAKE = REPOSITORY_ROOT / "ros_ws" / "src" / "restocker_task_executor" / "CMakeLists.txt"
NODE = (
    REPOSITORY_ROOT
    / "ros_ws"
    / "src"
    / "restocker_task_executor"
    / "src"
    / "inspect_station_node.cpp"
)
LEDGER = (
    REPOSITORY_ROOT
    / "ros_ws"
    / "src"
    / "restocker_task_executor"
    / "include"
    / "restocker_task_executor"
    / "inspect_station_ledger.hpp"
)
COORDINATOR = (
    REPOSITORY_ROOT
    / "ros_ws"
    / "src"
    / "restocker_task_executor"
    / "src"
    / "restock_action_coordinator_node.cpp"
)
SELECTION_HEADER = (
    REPOSITORY_ROOT
    / "ros_ws"
    / "src"
    / "restocker_task_executor"
    / "include"
    / "restocker_task_executor"
    / "task_selection.hpp"
)
STATION_SURFACE = "find_surface(workcell_geometry_, kInspectionStationSurfaceId)"
STATION_REGION_ASSIGNMENT = (
    "selection_config_.station_source_region_in_shelf = station->usable_bounds_in_shelf;"
)
LAUNCH = REPOSITORY_ROOT / "ros_ws" / "src" / "restocker_bringup" / "launch" / "baseline.launch.py"

INSPECT_ACTION = "restocker_interfaces/action/inspect_on_station.hpp"
UNRESOLVED_BRANCH = "SurveyTray::Result::REFUTATION_IDENTITY_UNRESOLVED"


def test_campaign_reads_the_switch_default_off() -> None:
    source = CAMPAIGN.read_text(encoding="utf-8")
    assert 'parameter<bool>("inspect_station", false)' in source
    assert "inspect_station_client_" in source
    assert INSPECT_ACTION in source


def test_campaign_diverts_before_the_human_mark() -> None:
    source = CAMPAIGN.read_text(encoding="utf-8")
    branch = source.index(UNRESOLVED_BRANCH)
    # The divert and the fallback human mark are both inside this branch; the divert must be
    # attempted before the unconditional push_back that defines today's behaviour.
    window = source[branch : branch + 6000]
    divert = window.index("inspect_on_station")
    human_mark = window.index("human_marks_.push_back")
    assert divert < human_mark, "the station divert must run before the run-long human mark"
    assert "max_station_inspections" in window
    assert "OUTCOME_MATCH" in window
    assert "OUTCOME_EXHAUSTED" in window
    assert "OUTCOME_DISCARDED" in window
    assert "OUTCOME_ABORTED" in window


def test_launch_argument_defaults_off_and_starts_the_node() -> None:
    source = LAUNCH.read_text(encoding="utf-8")
    declaration = 'DeclareLaunchArgument(\n                "inspect_station"'
    assert declaration in source
    argument = source.index(declaration)
    assert 'default_value="false"' in source[argument : argument + 300]
    assert 'executable="inspect_station_node"' in source
    assert '"inspect_station": ParameterValue(' in source
    assert "inspect_station_node," in source


def test_node_uses_the_ledger_outcome_mapping() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert "inspect_result_code" in source
    assert "inspect_station::resolve_outcome" in source
    assert "SURFACE_INSPECTION_STATION" in source
    assert "SURFACE_DISCARD" in source


def test_node_commands_a_confirm_viewpoint_before_every_look() -> None:
    source = NODE.read_text(encoding="utf-8")
    # The real motion leg: build the pilot's direct pad pose and send it as one /survey_viewpoint
    # camera pose, then wait for its arrival and a settle before announcing the look.
    assert "inspect_station::direct_pad_confirm_pose" in source
    assert "camera_optical_pose" in source
    assert "survey_viewpoint_action_name" in source
    prepare = source.index("bool InspectStationNode::prepare_station_look")
    prepare_end = source.index(
        "InspectStationNode::LookResult InspectStationNode::station_look", prepare
    )
    window = source[prepare:prepare_end]
    view = window.index("move_to_confirm_view(")
    settle = window.index("view_settle_")
    publish = window.index("publish_station_target(")
    gate = window.index("confirm_pad_world_state(", publish)
    assert view < settle < publish < gate
    # The view failure returns before the settle/publish (no stale-stance target).
    assert window.index("if (!move_to_confirm_view(") < publish
    # station_look is prepare (view arrival + settle + target + gate) and only then the read.
    station = source[prepare_end:]
    assert station.index("prepare_station_look(") < station.index("return look(")
    assert '"view_settle_ms"' in source
    assert '"max_view_retries"' in source


def test_node_confirm_geometry_is_the_030_m_36_degree_pose() -> None:
    source = NODE.read_text(encoding="utf-8")

    def default(name: str) -> float:
        match = re.search(rf'"{re.escape(name)}",\s*([0-9.]+)', source)
        assert match is not None, name
        return float(match.group(1))

    assert default("confirm_standoff_m") == 0.30
    assert default("confirm_tall_standoff_m") == 0.38
    assert default("confirm_tall_height_m") == 0.21
    assert default("confirm_elevation_deg") == 36.0
    # The standoff is chosen per product from the catalogue height.
    assert "inspect_station::pad_confirm_standoff_m" in source


def test_node_decouples_the_look_and_turn_stances() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert '"turn_stance_standoff_m", 0.30' in source
    assert '"turn_stance_elevation_deg", 36.0' in source
    # Before every turn and every retry, the turn stance is commanded with its own standoff.
    assert "station turn stance" in source
    assert "station turn retry" in source
    assert source.count("turn_stance_standoff_m_") >= 2
    # The look still uses the framing standoff.
    assert "look_standoff" in source
    assert "pad_confirm_standoff_m(" in source


def test_node_hard_stops_on_a_stranded_reservation() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert "reservation_active" in source
    assert "!cycle.reservation_active" in source
    assert "left an active reservation (stranded)" in source


def test_node_ledger_uses_a_single_sweep_direction() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert '"sweep_default_direction"' in source
    assert "ledger.default_direction" in source
    ledger = LEDGER.read_text(encoding="utf-8")
    assert "net_turn_deg_" in ledger
    assert "sweep_direction" in ledger
    assert "direction_" in ledger


def test_node_retries_a_unchanged_turn_once() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert "turn_retry_allowed" in source
    assert '"max_turn_retries"' in source
    assert "move_to_confirm_view" in source
    assert "station turn retry" in source
    assert "did not move the product" in source
    assert "OUTCOME_FAILED_UNCHANGED" in source
    assert "OUTCOME_REFUSED_UNCHANGED" in source
    # B11: the ledger step is the full bound in the suggestion's direction; no guidance floor.
    assert "minimum_turn_guidance_deg" not in source


def test_node_retries_a_not_retracked_place_once() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert "place_retry_allowed" in source
    assert '"max_place_retries"' in source
    assert "pad_gate_failed" in source
    assert "OUTCOME_REPLACED_NOT_RETRACKED" in source
    assert "retrying the place once" in source
    # B15: the gate/re-announce retry is decided before the first look, independent of whether
    # station_look later fails at the confirm leg or times out with no observation. Preparation
    # itself waits for view arrival and settle before announcing.
    block_start = source.index("// B12/B15/B16:")
    first_look = source.index("look_result = station_look(")
    block = source[block_start:first_look]
    assert "place_retry_allowed" in block
    assert "prepare_station_look(" in block


def test_node_finalizes_the_station_target() -> None:
    source = NODE.read_text(encoding="utf-8")
    # B8: MATCH and abort already cancel; the pre-transfer refresh now finalizes too.
    assert "cancel_station_target(goal.source_object_id);" in source
    assert "cancel_station_target(context.source_object_id);" in source
    refresh = source.index("void InspectStationNode::run_refresh")
    window = source[
        refresh : source.index(
            "double InspectStationNode::product_half_height_m", refresh
        )
    ]
    assert "cancel_station_target(context.source_object_id);" in window
    # The cancel carries is_final=true so perception's is_final path clears the claim/settle_move.
    cancel = source.index("void InspectStationNode::cancel_station_target")
    cancel_window = source[
        cancel : source.index("bool InspectStationNode::good_station_cycle", cancel)
    ]
    assert "message.is_final = true;" in cancel_window


def test_campaign_station_match_refreshes_before_the_transfer() -> None:
    source = CAMPAIGN.read_text(encoding="utf-8")
    # A station MATCH sets the flag, and after the boundary re-measure/lane re-survey the campaign
    # asks the station node for one fresh re-look immediately before the pinned transfer.
    assert "confirmed_from_station" in source
    assert "refresh_station_source" in source
    assert "station_refresh_topic" in source
    start = source.index("if (confirmed_from_station && confirmed_source)")
    window = source[start : start + 900]
    assert "refresh_station_source(" in window
    assert "the pinned transfer is not sent against a stale source" in window


def test_campaign_refresh_waits_for_the_station_look_verdict() -> None:
    source = CAMPAIGN.read_text(encoding="utf-8")
    assert "refresh_verdict_accepted" in source
    assert "station_verdicts_" in source
    assert "identity_evidence_kinds" in source
    assert "fresh station_look verdict" in source
    # The release is not a newer observation timestamp from the world-state measurement: the
    # placed pose hint would satisfy that and is exactly the B7 failure.
    start = source.index("bool refresh_station_source")
    window = source[start : source.index("measurement_snapshot()", start)]
    assert "refresh_verdict_accepted" in window
    assert "tray_stock_observation_ns" not in window
    assert "station_look" in window
    # B10: the deadline covers a loaded look, and a late verdict is reported, not silently stale.
    assert "station_refresh_timeout_sec\", 120.0" in source
    assert "arrived after the" in window
    assert "no fresh station_look verdict within" in window


def test_node_has_the_pre_transfer_refresh_look() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert "refresh_look_topic" in source
    assert "on_refresh_request" in source
    assert "run_refresh" in source
    assert "remember_match" in source


def test_node_ignores_the_placed_hint_when_reading_a_verdict() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert "inspect_station::is_station_verdict" in source
    assert "inspect_station::station_observation_verdict" in source
    assert "must not end this look or count as a verdict" in source
    # The pad gate is a separate world-state snapshot path; the hint is what moves the object to
    # the pad there, so the gate does not apply the station_look filter.
    assert "confirm_pad_world_state" in source
    assert "GetWorldState::Request" in source


def test_node_has_a_world_state_pad_gate() -> None:
    source = NODE.read_text(encoding="utf-8")
    assert "GetWorldState" in source
    assert "confirm_pad_world_state" in source
    assert "inspect_station::pad_pose_good" in source
    assert "TRACKING_TRACKED" in source
    assert "GRASP_FREE" in source
    assert '"pad_pose_tolerance_m", 0.08' in source
    assert '"pad_z_tolerance_m", 0.02' in source
    assert '"pad_settle_s", 3.0' in source
    assert "pad_settle_" in source
    # The gate is passed the product centre's expected pad height, and rejects the tray z.
    assert "confirm_pad_world_state(source_object_id, x, y, target_z, detail)" in source
    assert "object_z" in source


def test_node_budget_and_height_follow_the_pilot_corrections() -> None:
    source = NODE.read_text(encoding="utf-8")
    # The sweep budget covers the prime tray look that shares the ladder key: maximum_steps + 2.
    assert '"confirm_look_budget", static_cast<double>(ledger.maximum_steps) + 2.0' in source
    # Per-product height comes from the executor's catalogue, not the 0.145 fallback.
    assert "ProductCollisionCatalog" in source
    assert "product_catalog_path" in source
    assert "SolidPrimitive::CYLINDER_HEIGHT" in source
    assert "product_half_height_m(*reference_observation)" in source


def test_launch_passes_the_catalogue_pose_and_gate() -> None:
    source = LAUNCH.read_text(encoding="utf-8")
    assert '"product_catalog_path": product_catalog' in source
    assert '"confirm_standoff_m": 0.30' in source
    assert '"confirm_tall_standoff_m": 0.38' in source
    assert '"confirm_tall_height_m": 0.21' in source
    assert '"confirm_elevation_deg": 36.0' in source
    assert '"turn_stance_standoff_m": 0.30' in source
    assert '"turn_stance_elevation_deg": 36.0' in source
    assert '"world_state_service_name": "/world_state/get_snapshot"' in source
    assert '"pad_pose_tolerance_m": 0.08' in source
    assert '"pad_z_tolerance_m": 0.02' in source
    assert '"pad_settle_s": 3.0' in source
    assert '"refresh_look_topic": "/inspect_station/refresh_look"' in source
    assert '"look_timeout_ms": 120000' in source
    assert '"view_settle_ms": 400' in source
    assert '"max_view_retries": 1' in source
    assert '"station_refresh_topic": "/inspect_station/refresh_look"' in source
    assert '"station_observation_topic": "/perception/object_observations"' in source
    assert '"station_refresh_timeout_sec": 120.0' in source
    assert '"confirm_look_budget": 8.0' not in source
    assert '"max_place_retries": 1' in source
    assert '"sweep_default_direction": 1' in source


def test_cmake_registers_the_node_and_the_ledger_test() -> None:
    source = CMAKE.read_text(encoding="utf-8")
    assert "src/inspect_station_node.cpp" in source
    assert "inspect_station_node" in source
    assert "test_inspect_station_ledger" in source


def test_coordinator_selection_carries_the_station_source_region() -> None:
    """A MATCH is transferred by a pinned RestockProduct whose source sits on the pad.

    The pad is outside the stock region, so the coordinator's selection config needs the station
    as a second source region or the pinned goal is refused ObjectOutsideStock. The region is the
    surface's ``usable_bounds_in_shelf``, loaded only when the workcell has that surface; a
    pre-CMB-126 workcell leaves the optional unset and selection is exactly as before.
    """
    source = COORDINATOR.read_text(encoding="utf-8")
    assert STATION_SURFACE in source
    # Exactly one write: absence of the surface must not be papered over by another assignment.
    assert source.count(STATION_REGION_ASSIGNMENT) == 1
    guard = source.index(STATION_SURFACE)
    guarded = source[guard : source.index("try {", guard)]
    assert STATION_REGION_ASSIGNMENT in guarded
    # A default-constructed optional is the false branch of that guard: no station, no region.
    header = SELECTION_HEADER.read_text(encoding="utf-8")
    assert "std::optional<Eigen::AlignedBox3d> station_source_region_in_shelf;" in header
    # The pinned path copies this same config into select_task_pair: no second station-only
    # config is built for the goal.
    selection = source.index("auto config = selection_config_;")
    window = source[selection : selection + 600]
    assert "select_task_pair(" in window
    assert "config, request)" in window


if __name__ == "__main__":
    test_campaign_reads_the_switch_default_off()
    test_campaign_diverts_before_the_human_mark()
    test_launch_argument_defaults_off_and_starts_the_node()
    test_node_uses_the_ledger_outcome_mapping()
    test_node_commands_a_confirm_viewpoint_before_every_look()
    test_node_confirm_geometry_is_the_030_m_36_degree_pose()
    test_node_decouples_the_look_and_turn_stances()
    test_node_ledger_uses_a_single_sweep_direction()
    test_node_hard_stops_on_a_stranded_reservation()
    test_node_retries_a_unchanged_turn_once()
    test_node_retries_a_not_retracked_place_once()
    test_node_finalizes_the_station_target()
    test_campaign_station_match_refreshes_before_the_transfer()
    test_campaign_refresh_waits_for_the_station_look_verdict()
    test_node_has_the_pre_transfer_refresh_look()
    test_node_ignores_the_placed_hint_when_reading_a_verdict()
    test_node_has_a_world_state_pad_gate()
    test_node_budget_and_height_follow_the_pilot_corrections()
    test_launch_passes_the_catalogue_pose_and_gate()
    test_cmake_registers_the_node_and_the_ledger_test()
    test_coordinator_selection_carries_the_station_source_region()
