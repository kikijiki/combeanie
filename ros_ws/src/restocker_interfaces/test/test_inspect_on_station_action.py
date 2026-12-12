# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Static contract for the inspection-station action (CMB-126)."""

from restocker_interfaces.action import InspectOnStation


def test_goal_defaults_and_identity_fields() -> None:
    goal = InspectOnStation.Goal()
    assert goal.source_object_id == ""
    assert goal.object_id == 0
    assert goal.anchor_lane_id == ""
    assert not goal.discard_if_unmatched


def test_result_outcome_set_is_disjoint_and_defaults_unset() -> None:
    result = InspectOnStation.Result()
    expected = {
        "OUTCOME_UNSET": 0,
        "OUTCOME_MATCH": 1,
        "OUTCOME_EXHAUSTED": 2,
        "OUTCOME_DISCARDED": 3,
        "OUTCOME_ABORTED": 4,
    }
    for name, value in expected.items():
        assert getattr(result, name) == value
    assert result.outcome == result.OUTCOME_UNSET
    assert result.detail == ""
    assert result.sku == ""
    assert result.steps == 0
    assert result.accumulated_turn_deg == 0.0
    assert result.pending_views == 0


def test_feedback_reports_the_sweep_progress() -> None:
    feedback = InspectOnStation.Feedback()
    assert feedback.state == ""
    assert feedback.step == 0
    assert feedback.accumulated_turn_deg == 0.0
