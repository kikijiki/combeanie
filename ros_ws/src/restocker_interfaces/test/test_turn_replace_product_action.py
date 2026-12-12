# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Static contracts for the turn/replace product action (CMB-126 surfaces)."""

from restocker_interfaces.action import TurnReplaceProduct


def test_goal_surface_constants_are_fixed_workcell_furniture() -> None:
    goal = TurnReplaceProduct.Goal()
    assert goal.SURFACE_TRAY == 0
    assert goal.SURFACE_INSPECTION_STATION == 1
    assert goal.SURFACE_DISCARD == 2
    surfaces = [
        goal.SURFACE_TRAY,
        goal.SURFACE_INSPECTION_STATION,
        goal.SURFACE_DISCARD,
    ]
    assert len(set(surfaces)) == len(surfaces)
    # The zero default keeps the shipped tray cycle, so an unaware caller never reaches the
    # station or the discard box.
    assert goal.target_surface == goal.SURFACE_TRAY
    assert goal.target_surface == 0


def test_goal_defaults_are_the_shipped_tray_cycle() -> None:
    goal = TurnReplaceProduct.Goal()
    assert goal.source_object_id == ""
    assert goal.object_id == 0
    assert goal.anchor_lane_id == ""
    assert goal.turn_deg == 0.0
    assert goal.forward_m == 0.0
    assert not goal.staged
    assert not goal.has_target
    assert goal.target_x == 0.0
    assert goal.target_y == 0.0


def test_result_surface_and_discard_evidence_default_to_the_tray_cycle() -> None:
    result = TurnReplaceProduct.Result()
    # target_x/y stay tray-only, so a default result names the tray as the surface it set the
    # product down on and claims nothing about scrapping.
    assert result.placed_surface == TurnReplaceProduct.Goal.SURFACE_TRAY
    assert result.placed_surface == 0
    assert result.scrapped is False
    assert result.outcome == result.OUTCOME_UNSET
    assert result.detail == ""
    assert result.object_held is False
    assert result.product_displaced is False
    assert result.reservation_active is False
    assert result.has_final_pose is False
    assert result.retrack_latency_s == 0.0


def test_result_outcome_set_is_disjoint_and_includes_discarded() -> None:
    result = TurnReplaceProduct.Result()
    expected = {
        "OUTCOME_UNSET": 0,
        "OUTCOME_TURNED_AND_REPLACED": 1,
        "OUTCOME_REPLACED_NOT_RETRACKED": 2,
        "OUTCOME_REFUSED_UNCHANGED": 3,
        "OUTCOME_FAILED_UNCHANGED": 4,
        "OUTCOME_RETURNED_TO_ORIGINAL": 5,
        "OUTCOME_DISPLACED_RELEASED": 6,
        "OUTCOME_HELD_OPERATOR_REQUIRED": 7,
        "OUTCOME_CANCELED": 8,
        "OUTCOME_DECLINED_UNCHANGED": 9,
        "OUTCOME_DISCARDED": 10,
    }
    for name, value in expected.items():
        assert getattr(result, name) == value
    assert result.OUTCOME_DISCARDED == 10
    values = list(expected.values())
    assert len(set(values)) == len(values)
    assert set(values) == set(range(len(values)))
