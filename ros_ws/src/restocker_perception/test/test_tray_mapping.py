# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Handles, verdict mapping and crops of the learned tray duty (pure Python, no ROS, no model)."""

import math

import pytest
from restocker_perception.proposals.geometry import Proposal, ProposalConfig
from restocker_perception.tray import mapping
from restocker_perception.tray.handles import HandleAssigner, ManifestObject

SKU_MAP = {
    "2000000000015": mapping.SkuInfo("GEN-001", "cylinder", 0.033, 0.122),
    "2000000000176": mapping.SkuInfo("GEN-017", "box"),
}


def _proposal(kind="disc", cls="can", radius=0.033, height=0.122, centre=(0.0, -0.8)):
    return Proposal(
        proposal_id=1,
        surface="tray",
        kind=kind,
        centre_world=centre,
        top_z_m=0.692,
        height_m=height,
        radius_m=radius,
        area_m2=0.003,
        n_pixels=500,
        bbox=(0, 0, 40, 40),
        catalogue_class=cls if kind == "disc" else None,
    )


def _reply(status=0, sku="2000000000015", has_sku=True, available=True, reason="text"):
    return {
        "status": status,
        "sidecar_available": available,
        "has_sku": has_sku,
        "sku": sku,
        "rung": "text",
        "reason": reason,
        "look_index": 0,
    }


def test_identified_cylinder_maps_to_the_lane_sku():
    fields = mapping.identity_from_reply(_proposal(), _reply(), SKU_MAP)
    assert fields["identity_state"] == mapping.IDENTITY_IDENTIFIED
    assert fields["has_sku"] and fields["sku"] == "GEN-001"
    assert fields["identity_evidence_kinds"] == ["text", "geometry"]


@pytest.mark.parametrize(
    ("status", "state", "word"),
    [(1, 0, "not_yet"), (2, 2, "needs_human"), (3, 2, "unknown")],
)
def test_other_verdicts_never_carry_a_sku(status, state, word):
    fields = mapping.identity_from_reply(
        _proposal(), _reply(status, has_sku=False, sku=""), SKU_MAP
    )
    assert fields["identity_state"] == state
    assert not fields["has_sku"] and fields["sku"] == ""
    assert fields["identity_reason"].startswith(word)


def test_a_missing_sidecar_is_unknown_not_identified():
    for reply in (None, _reply(available=False)):
        fields = mapping.identity_from_reply(_proposal(), reply, SKU_MAP)
        assert (
            fields["identity_state"] == mapping.IDENTITY_UNKNOWN_PRODUCT and not fields["has_sku"]
        )


def test_a_shape_that_contradicts_the_registered_product_is_unknown():
    box_named = mapping.identity_from_reply(_proposal(), _reply(sku="2000000000176"), SKU_MAP)
    assert box_named["identity_state"] == mapping.IDENTITY_UNKNOWN_PRODUCT
    assert "geometry_contradicts" in box_named["identity_reason"]
    can_named = mapping.identity_from_reply(_proposal(kind="rect", cls=None), _reply(), SKU_MAP)
    assert can_named["identity_state"] == mapping.IDENTITY_UNKNOWN_PRODUCT
    big = mapping.identity_from_reply(_proposal(radius=0.045, height=0.29), _reply(), SKU_MAP)
    assert big["identity_state"] == mapping.IDENTITY_UNKNOWN_PRODUCT
    fits = mapping.identity_from_reply(
        _proposal(kind="rect", cls=None), _reply(sku="2000000000176"), SKU_MAP
    )
    assert fits["sku"] == "GEN-017"


def test_an_unmapped_product_is_not_named():
    fields = mapping.identity_from_reply(_proposal(), _reply(sku="9999"), SKU_MAP)
    assert fields["identity_state"] == mapping.IDENTITY_UNKNOWN_PRODUCT and not fields["has_sku"]


def test_class_and_pose_follow_the_geometry():
    assert mapping.product_class_of(_proposal()) == mapping.PRODUCT_CLASS_CAN
    assert (
        mapping.product_class_of(_proposal(cls="large_bottle"))
        == mapping.PRODUCT_CLASS_LARGE_BOTTLE
    )
    assert (
        mapping.product_class_of(_proposal(cls="contour_bottle")) == mapping.PRODUCT_CLASS_UNKNOWN
    )
    assert mapping.product_class_of(_proposal(kind="rect", cls=None)) == mapping.PRODUCT_CLASS_BOX
    assert (
        mapping.product_class_of(_proposal(kind="blob", cls=None)) == mapping.PRODUCT_CLASS_UNKNOWN
    )
    x, y, z = mapping.pose_of(_proposal())
    assert (x, y) == (0.0, -0.8) and z == pytest.approx(0.692 - 0.061)


def _manifest():
    return [
        ManifestObject("sim:a", "GEN-001", "can", (0.0, -0.80, 0.63)),
        ManifestObject("sim:b", "GEN-002", "can", (0.0, -0.88, 0.63)),
        ManifestObject("sim:c", "GEN-003", "can", (0.13, -0.80, 0.63)),
    ]


def test_handles_are_pose_gated_and_follow_the_object():
    assigner = HandleAssigner(_manifest())
    out = assigner.assign([(0.005, -0.801), (0.131, -0.80)])
    assert [o.source_object_id for o in out] == ["sim:a", "sim:c"]
    # The reference followed the object to (0.005, -0.801): a small step binds, a jump does not.
    assert assigner.assign([(0.02, -0.80)])[0].source_object_id == "sim:a"
    assert assigner.assign([(0.07, -0.80)]) == [None]
    assert assigner.refusals["outside"] == 1


def test_a_replaced_product_is_found_again_at_its_new_pose_under_its_handle():
    assigner = HandleAssigner(_manifest())
    # Set down 8 cm toward the robot: outside the gate, so it is nobody's until announced.
    assert assigner.assign([(0.0, -0.72), (0.0, -0.88)]) == [None, _manifest_object("sim:b")]
    assert assigner.expect_move("sim:a", 0.12)
    out = assigner.assign([(0.001, -0.72), (0.0, -0.88)])
    assert [o.source_object_id for o in out] == ["sim:a", "sim:b"]
    assert assigner.moving() == {}
    # The reference followed it: the next look binds normally, and the old spot binds nothing.
    assert assigner.assign([(0.002, -0.719)])[0].source_object_id == "sim:a"
    assert assigner.assign([(0.0, -0.80)]) == [None]


def test_an_announced_move_never_takes_another_instances_object_or_two_unexplained_ones():
    assigner = HandleAssigner(_manifest())
    assigner.expect_move("sim:a", 0.12)
    # sim:b stands where it was: it keeps its own handle, nothing is left for sim:a.
    out = assigner.assign([(0.0, -0.88)])
    assert [o.source_object_id for o in out] == ["sim:b"]
    assert assigner.moving() == {"sim:a": 0.12}
    # Two unexplained objects in range: not a safe claim, so neither is named.
    assert assigner.assign([(0.0, -0.72), (-0.06, -0.74)]) == [None, None]
    assert "sim:a" in assigner.moving()
    # The final notice ends the search and moves the reference to where it was set down.
    assigner.settle_move("sim:a", (0.0, -0.72))
    assert assigner.moving() == {}
    assert assigner.assign([(0.0, -0.72)])[0].source_object_id == "sim:a"


def test_a_staged_product_is_found_again_at_the_announced_spot_far_from_where_it_stood():
    assigner = HandleAssigner(_manifest())
    # Carried 0.6 m across the tray: far outside any radius around where it stood.
    assert assigner.expect_at("sim:a", (-0.55, -0.82), 0.05)
    out = assigner.assign([(-0.552, -0.821), (0.0, -0.88)])
    assert [o.source_object_id for o in out] == ["sim:a", "sim:b"]
    assert assigner.moving() == {}
    # The reference followed it: the next look binds at the spot and the old place binds nothing.
    assert assigner.assign([(-0.55, -0.82)])[0].source_object_id == "sim:a"
    assert assigner.assign([(0.0, -0.80)]) == [None]


def test_an_announced_spot_never_takes_a_candidate_outside_its_radius_or_two_inside_it():
    assigner = HandleAssigner(_manifest())
    assigner.expect_at("sim:a", (-0.55, -0.82), 0.05)
    # Something stands 0.2 m from the announced spot: nobody's.
    assert assigner.assign([(-0.35, -0.82)]) == [None]
    assert "sim:a" in assigner.moving()
    # Two unexplained candidates at the spot: not a safe claim.
    assert assigner.assign([(-0.55, -0.82), (-0.58, -0.84)]) == [None, None]
    assert "sim:a" in assigner.moving()
    # A product that never left keeps its handle by the ordinary pose gate: the announced spot adds
    # a place to look, it does not take the old one away.
    assert assigner.assign([(0.0, -0.80)])[0].source_object_id == "sim:a"


def test_an_announced_spot_of_an_unknown_product_is_ignored():
    assert not HandleAssigner(_manifest()).expect_at("sim:zzz", (0.0, 0.0), 0.05)


def test_an_announced_move_of_an_unknown_product_is_ignored():
    assert not HandleAssigner(_manifest()).expect_move("sim:zzz", 0.12)


def _manifest_object(name):
    return next(o for o in _manifest() if o.source_object_id == name)


def test_ambiguous_and_contested_detections_are_refused():
    assigner = HandleAssigner(_manifest())
    assert assigner.assign([(0.0, -0.84)]) == [None]
    contested = HandleAssigner(_manifest()).assign([(0.002, -0.80), (-0.002, -0.80)])
    assert contested == [None, None]


def test_crop_geometry_matches_the_recorded_views():
    box, half = mapping.crop_geometry((320, 240), 0.35, 700.0, 0.122, 0.033, (480, 640))
    side = 1.2 * 0.122 * 700.0 / 0.35
    assert box[2] - box[0] == pytest.approx(side, abs=2)
    assert half == pytest.approx(side / 1.2 * 0.033 / 0.122)
    assert mapping.crop_geometry((5, 5), 5.0, 700.0, 0.1, 0.03, (480, 640)) is None


def test_azimuth_is_the_camera_direction_from_the_object():
    assert mapping.azimuth_deg((1.0, 0.0), (0.0, 0.0)) == pytest.approx(0.0)
    assert mapping.azimuth_deg((0.0, -1.0), (0.0, 0.0)) == pytest.approx(270.0)
    assert math.isclose(mapping.UNMEASURED_ROTATION_VARIANCE, (2 * math.pi) ** 2 / 12)
    assert ProposalConfig().catalogue_radius_tol_m == 0.009


def test_guidance_summary_names_what_the_ladder_saw_and_advised():
    reply = {
        "status": 1,
        "guidance_kind": "turn",
        "has_facing": True,
        "estimated_facing_deg": 135.0,
        "visible_face": "",
        "has_turn": True,
        "suggested_turn_deg": -95.0,
        "facing_low_confidence": False,
        "look_index": 1,
    }
    text = mapping.guidance_summary(reply)
    assert "kind=turn" in text and "facing=135" in text and "turn=-95.0" in text
    assert "look=1" in text
    assert mapping.guidance_summary({"status": 1, "has_turn": False}) == (
        "kind=- facing=- face=- turn=- low_conf=no look=-"
    )
    assert mapping.guidance_summary(None) == "no reply"


def test_a_small_future_gap_uses_the_newest_transform_and_a_large_one_does_not():
    assert mapping.within_future_gap(10.03, 10.00, 0.06)
    assert mapping.within_future_gap(10.00, 10.00, 0.06)
    assert not mapping.within_future_gap(10.20, 10.00, 0.06)
    # An image older than the newest transform takes the normal path.
    assert not mapping.within_future_gap(9.90, 10.00, 0.06)
    assert not mapping.within_future_gap(float("nan"), 10.0, 0.06)
