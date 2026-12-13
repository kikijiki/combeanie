# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Handles, verdict mapping and crops of the learned tray duty (pure Python, no ROS, no model)."""

import math
from types import SimpleNamespace

import numpy as np
import pytest
from restocker_perception.proposals.geometry import (
    STATION_PAD_CENTER_WORLD_XYZ_M,
    STATION_PAD_SIZE_XY_M,
    CameraModel,
    Proposal,
    ProposalConfig,
    SupportSurface,
    propose,
    station_surface,
    tray_surface,
)
from restocker_perception.tray import mapping, station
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


# --- inspection station (CMB-126) ---------------------------------------------------------------
# The pad is the tray's second surface: same proposer, same handles, one confirm look at a time.
# Everything here is pure (numpy and cv2 only, no ROS, no model).


def _quaternion_from_matrix(m):
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        return [
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
            0.25 * s,
        ]
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        return [
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[2][1] - m[1][2]) / s,
        ]
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        return [
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
            (m[0][2] - m[2][0]) / s,
        ]
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
    return [
        (m[0][2] + m[2][0]) / s,
        (m[1][2] + m[2][1]) / s,
        0.25 * s,
        (m[1][0] - m[0][1]) / s,
    ]


def _look_at_optical(eye, target):
    """Optical +Z on the boresight, +Y image-down, world +Z up in the image."""

    def unit(v):
        norm = math.sqrt(sum(c * c for c in v))
        return [c / norm for c in v]

    def cross(a, b):
        return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]

    boresight = unit([t - e for t, e in zip(target, eye, strict=True)])
    down = [0.0, 0.0, -1.0]
    along = sum(d * b for d, b in zip(down, boresight, strict=True))
    perpendicular = unit([d - along * b for d, b in zip(down, boresight, strict=True)])
    axis_x = unit(cross(perpendicular, boresight))
    axis_y = cross(boresight, axis_x)
    return _quaternion_from_matrix(
        [[axis_x[row], axis_y[row], boresight[row]] for row in range(3)]
    )


def _render_flat_pad(
    eye, aim, floor_z, products, width=640, height=480, fx=700.0, pose_world=None
):
    """
    Z-depth of a flat plane and upright cylinders standing on it (analytic, no simulator).

    ``pose_world`` overrides the look-at optical pose, so a test can render through a pose the
    arm actually held (the station's set-down stance, whose roll a look-at construction cannot
    express).
    """
    pose = (
        tuple(float(v) for v in pose_world)
        if pose_world is not None
        else tuple([*eye, *_look_at_optical(eye, aim)])
    )
    camera = CameraModel(
        fx,
        fx,
        width / 2.0,
        height / 2.0,
        width,
        height,
        pose,
    )
    rays, origin = camera.rays_world()
    with np.errstate(divide="ignore", invalid="ignore"):
        floor = (floor_z - origin[2]) / rays[..., 2]
    depth = np.where((floor > 0.0) & np.isfinite(floor), floor, 0.0)
    best = np.where(depth > 0.0, depth, np.inf)
    for centre_x, centre_y, radius, height_m in products:
        offset_x, offset_y = origin[0] - centre_x, origin[1] - centre_y
        a = rays[..., 0] ** 2 + rays[..., 1] ** 2
        b = 2.0 * (offset_x * rays[..., 0] + offset_y * rays[..., 1])
        c = offset_x * offset_x + offset_y * offset_y - radius * radius
        discriminant = b * b - 4.0 * a * c
        root = np.sqrt(np.maximum(discriminant, 0.0))
        side_t = np.where(
            discriminant >= 0.0, (-b - root) / (2.0 * np.maximum(a, 1.0e-12)), np.inf
        )
        side_z = origin[2] + side_t * rays[..., 2]
        side = (
            np.isfinite(side_t)
            & (side_t > 0.0)
            & (side_z >= floor_z - 1.0e-9)
            & (side_z <= floor_z + height_m + 1.0e-9)
        )
        top_t = (floor_z + height_m - origin[2]) / rays[..., 2]
        top_x = origin[0] + top_t * rays[..., 0]
        top_y = origin[1] + top_t * rays[..., 1]
        top = (
            (top_t > 0.0)
            & np.isfinite(top_t)
            & ((top_x - centre_x) ** 2 + (top_y - centre_y) ** 2 <= radius * radius)
        )
        hit = np.minimum(np.where(side, side_t, np.inf), np.where(top, top_t, np.inf))
        best = np.where(np.isfinite(hit), np.minimum(best, hit), best)
    return camera, np.where(np.isfinite(best), best, 0.0)


def test_the_station_pad_yields_a_disc_proposal_from_a_synthetic_depth_image():
    pytest.importorskip("cv2")
    camera, depth = _render_flat_pad(
        (-1.10, -0.55, 1.30),
        (-1.10, -0.80, 0.87),
        STATION_PAD_CENTER_WORLD_XYZ_M[2],
        [(-1.10, -0.80, 0.033, 0.122)],
    )
    found = propose(depth, camera, [station_surface()])
    assert len(found.proposals) == 1
    proposal = found.proposals[0]
    assert proposal.surface == "station" and proposal.kind == "disc"
    assert proposal.catalogue_class == "can"
    assert proposal.centre_world == pytest.approx((-1.10, -0.80), abs=0.004)
    assert proposal.height_m == pytest.approx(0.122, abs=0.006)
    assert proposal.top_z_m == pytest.approx(0.872, abs=0.006)


def test_the_station_pad_is_a_second_surface_and_the_tray_surface_is_unchanged():
    assert tray_surface() == SupportSurface(
        "tray", (-0.68, 0.68), (-1.055, -0.545), 0.570, 0.0, 0.35
    )
    pad = station_surface()
    assert pad.name == "station" and pad.floor_b == 0.0
    assert pad.x_range == pytest.approx(
        (
            STATION_PAD_CENTER_WORLD_XYZ_M[0] - STATION_PAD_SIZE_XY_M[0] / 2.0,
            STATION_PAD_CENTER_WORLD_XYZ_M[0] + STATION_PAD_SIZE_XY_M[0] / 2.0,
        )
    )
    assert pad.y_range == pytest.approx(
        (
            STATION_PAD_CENTER_WORLD_XYZ_M[1] - STATION_PAD_SIZE_XY_M[1] / 2.0,
            STATION_PAD_CENTER_WORLD_XYZ_M[1] + STATION_PAD_SIZE_XY_M[1] / 2.0,
        )
    )
    assert pad.floor_a == STATION_PAD_CENTER_WORLD_XYZ_M[2]
    # The pad is 0.30 x 0.30 at the pinned shelf-frame centre shifted into world.
    assert STATION_PAD_SIZE_XY_M == (0.30, 0.30)
    assert STATION_PAD_CENTER_WORLD_XYZ_M == (-1.10, -0.80, 0.75)


def _station_message(
    handle="sim:a",
    placed=(-1.10, -0.80, 0.75),
    tolerance=0.05,
    budget=8.0,
    final=False,
):
    return SimpleNamespace(
        source_object_id=handle,
        placed=SimpleNamespace(x=placed[0], y=placed[1], z=placed[2]),
        placed_tolerance_m=tolerance,
        expect_within_m=budget,
        is_final=final,
    )


def test_a_station_target_claims_the_handle_at_the_pad():
    target = station.target_from_message(_station_message(), default_budget=8)
    assert target is not None
    assert (target.x, target.y, target.z) == (-1.10, -0.80, 0.75)
    assert target.handle == "sim:a" and target.look_budget == 8
    assigner = HandleAssigner(_manifest())
    # Carried 0.6 m across the cell: outside every radius around where it stood, so only the
    # station announcement can claim it.
    assert assigner.assign([(-1.101, -0.799)]) == [None]
    assert assigner.expect_at(target.handle, (target.x, target.y), target.claim_radius_m)
    out = assigner.assign([(-1.101, -0.799), (0.0, -0.88)])
    assert [o.source_object_id for o in out] == ["sim:a", "sim:b"]
    assert assigner.moving() == {}
    # The reference followed it to the pad: the next look binds there without an announcement.
    assert assigner.assign([(-1.10, -0.80)])[0].source_object_id == "sim:a"


def test_a_station_target_without_a_handle_or_point_is_refused():
    assert station.target_from_message(_station_message(handle="")) is None
    broken = _station_message()
    broken.placed.x = math.nan
    assert station.target_from_message(broken) is None
    # is_final is the station cycle's cancel, not a look.
    assert station.target_from_message(_station_message(final=True)) is None


def test_a_station_target_defaults_its_budget_and_claim_radius():
    target = station.target_from_message(
        _station_message(tolerance=0.0, budget=0.0),
        default_budget=8,
        default_claim_radius_m=0.03,
    )
    assert target.look_budget == 8 and target.claim_radius_m == 0.03
    clamped = station.target_from_message(_station_message(budget=10_000.0))
    assert clamped.look_budget == station.MAX_LOOK_BUDGET


def test_a_finished_handle_is_reopened_at_the_station_and_kept_on_the_tray():
    # The station re-asks whatever was cached: a turn happened, the verdict is stale.
    assert station.reopens_finished(True, station=True)
    assert station.reopens_finished(False, station=True)
    # The tray path still short-circuits on a final verdict, exactly as before.
    assert not station.reopens_finished(True, station=False)
    assert station.reopens_finished(False, station=False)


def test_the_station_budget_maps_to_the_ladder_relook_count():
    # IdentifyObject counts looks after the first: eight looks is max_relooks = 7.
    assert station.max_relooks(8) == 7
    assert station.max_relooks(1) == 0
    assert station.max_relooks(0) == 0
    assert station.max_relooks(10_000) == 127


# --- the station look's viewpoint (CMB-126) ---------------------------------------------------
#
# The pilot's nine station looks all answered "not yet". The dumps show why: the look rides the
# set-down/release pose of the carry, a horizontal side grasp whose wrist camera points level, so
# the can's centre lands 147 px above a 720-px frame and the crop the ladder reads is the can's
# top face. These tests pin that geometry and the guard that refuses to read it.

# The exact served look from runs/station-dump/look_01_02.json (place step, GEN-004 can).
PILOT_VIEW_POSE = (-1.100, -0.576001, 0.973, 0.7071068, 0.0, -0.0, 0.7071068)
PILOT_CAN_CENTRE = (-1.10016, -0.80032, 0.81086)
PILOT_CAN_RADIUS_M = 0.03217
PILOT_CAN_HEIGHT_M = 0.12186
PILOT_FX = 702.0
PILOT_IMAGE = (720, 1280)


def test_the_pilot_station_view_projects_the_can_above_the_frame():
    projection = mapping.project_centre(
        PILOT_CAN_CENTRE, PILOT_VIEW_POSE, PILOT_FX, PILOT_FX, 640.0, 360.0
    )
    assert projection is not None
    u, v, depth_m = projection
    assert u == pytest.approx(639.5, abs=1.0)
    assert v == pytest.approx(-146.6, abs=1.0)
    assert depth_m == pytest.approx(0.2243, abs=0.002)
    # The can is 0.122 m tall at 0.224 m with fx 702: 382 px, so only its top ~40 px are in view.
    side_px = mapping.crop_side_px(PILOT_CAN_HEIGHT_M, PILOT_FX, depth_m)
    assert side_px == pytest.approx(457.0, abs=1.0)
    fits, why = mapping.crop_fits((u, v), side_px, PILOT_IMAGE)
    assert not fits
    assert "top" in why and "147" in why


def test_the_pilot_station_view_frames_only_the_can_top_from_depth_alone():
    # Not a proposal failure: the depth pipeline finds the can (the disc is 0.032 m at 0.28 m), and
    # the look is refused, not misread.
    pytest.importorskip("cv2")
    camera, depth = _render_flat_pad(
        (-1.100, -0.576, 0.973),
        (-1.100, -0.800, 0.973),
        STATION_PAD_CENTER_WORLD_XYZ_M[2],
        [(*PILOT_CAN_CENTRE[:2], PILOT_CAN_RADIUS_M, PILOT_CAN_HEIGHT_M)],
        width=PILOT_IMAGE[1],
        height=PILOT_IMAGE[0],
        fx=PILOT_FX,
        pose_world=PILOT_VIEW_POSE,
    )
    found = propose(depth, camera, [station_surface()])
    assert len(found.proposals) == 1
    proposal = found.proposals[0]
    u, v, depth_m = mapping.project_centre(
        mapping.pose_of(proposal), camera.pose_world, camera.fx, camera.fy, camera.cx, camera.cy
    )
    assert v < 0.0  # the product's centre is above the top edge of the image
    side_px = mapping.crop_side_px(
        max(2.0 * proposal.radius_m, proposal.height_m), camera.fx, depth_m
    )
    fits, why = mapping.crop_fits((u, v), side_px, PILOT_IMAGE)
    assert not fits and "leaves the top edge" in why


def test_a_confirm_viewpoint_at_the_pad_frames_the_whole_can():
    # 36 degrees above the pad at 0.30 m: the elevation the CMB-117 close-view study found reads
    # this can. The crop then fits and the can is entirely inside it.
    pytest.importorskip("cv2")
    centre = PILOT_CAN_CENTRE
    eye = (
        centre[0],
        centre[1] + 0.30 * math.cos(math.radians(36.0)),
        centre[2] + 0.30 * math.sin(math.radians(36.0)),
    )
    camera, depth = _render_flat_pad(
        eye,
        centre,
        STATION_PAD_CENTER_WORLD_XYZ_M[2],
        [(*centre[:2], PILOT_CAN_RADIUS_M, PILOT_CAN_HEIGHT_M)],
        width=PILOT_IMAGE[1],
        height=PILOT_IMAGE[0],
        fx=PILOT_FX,
    )
    found = propose(depth, camera, [station_surface()])
    assert len(found.proposals) == 1
    proposal = found.proposals[0]
    u, v, depth_m = mapping.project_centre(
        mapping.pose_of(proposal), camera.pose_world, camera.fx, camera.fy, camera.cx, camera.cy
    )
    side_px = mapping.crop_side_px(
        max(2.0 * proposal.radius_m, proposal.height_m), camera.fx, depth_m
    )
    fits, why = mapping.crop_fits((u, v), side_px, PILOT_IMAGE)
    assert fits, why
    # Both ends of the can project inside the image with the crop's own margin.
    half = side_px / 2.0
    for dz in (-PILOT_CAN_HEIGHT_M / 2.0, PILOT_CAN_HEIGHT_M / 2.0):
        _, end_v, _ = mapping.project_centre(
            (centre[0], centre[1], centre[2] + dz),
            camera.pose_world,
            camera.fx,
            camera.fy,
            camera.cx,
            camera.cy,
        )
        assert abs(end_v - v) < half


def test_a_look_refused_from_one_view_is_not_retried_until_the_arm_moves():
    assert station.same_view(PILOT_VIEW_POSE, PILOT_VIEW_POSE)
    nudged = list(PILOT_VIEW_POSE)
    nudged[1] += 0.002
    assert station.same_view(PILOT_VIEW_POSE, tuple(nudged))
    # The release pose and the retreat pose of the pilot are different viewpoints.
    retreat = (-1.258385, -0.641604, 0.973, 0.653281, 0.270598, 0.270598, 0.653281)
    assert not station.same_view(PILOT_VIEW_POSE, retreat)


# --- the station's name gate (CMB-126 wrong name) --------------------------------------------
#
# A GEN-008 bottle (unregistered, the registered GEN-007's look-alike) was named GEN-007 from the
# brand and kind band alone: the flavour that separates the twins was not read and, being no
# registered product's word, contradicted nothing. The ladder now accepts a station text name only
# when the look read the named product's flavour word; the gate below audits, never demotes.

GEN007_REPLY = {
    "status": 0,
    "sidecar_available": True,
    "has_sku": True,
    "sku": "2000000000077",
    "rung": "text",
    "reason": "label text with margin",
    "look_index": 0,
    "has_turn": True,
    "suggested_turn_deg": 45.0,
    "text_best_sku": "2000000000077",
    "text_best_score": 0.5292215943336487,
    "text_margin": 0.293832391500473,
    "text_matched": ["daltara", "tea"],
}
WHOLE_LABEL_REPLY = {
    **GEN007_REPLY,
    # 2000000000015 is the can this test module's SKU_MAP carries (GEN-001).
    "sku": "2000000000015",
    "text_best_sku": "2000000000015",
    "text_best_score": 1.0,
    "text_margin": 0.3333333432674408,
    "text_matched": ["fennlo", "mint", "sparkling"],
}


def test_a_partial_label_read_is_audited_not_demoted():
    # The ladder owns the discrimination rule (the flavour word); this gate only records what the
    # read covered. A back panel that reads "Talanova Lemon" (2 of 3 words) carries the flavour and
    # is a correct name the ladder may make (CMB-126 B14), so the reply is never demoted here.
    kept, note = station.gate_named_reply(dict(GEN007_REPLY))
    assert kept == GEN007_REPLY
    assert kept["status"] == 0 and kept["sku"]
    assert "partial label read" in note and "daltara" in note


def test_a_whole_label_read_needs_no_note():
    kept, note = station.gate_named_reply(dict(WHOLE_LABEL_REPLY))
    assert note == "" and kept == WHOLE_LABEL_REPLY


def test_a_barcode_name_stands_and_other_statuses_pass_through():
    barcode = {**GEN007_REPLY, "rung": "barcode", "text_best_score": 0.0}
    kept, note = station.gate_named_reply(dict(barcode))
    assert note == "" and kept["has_sku"]
    for status in (1, 2, 3):
        reply = {**GEN007_REPLY, "status": status, "has_sku": False, "sku": ""}
        kept, note = station.gate_named_reply(dict(reply))
        assert note == "" and kept["status"] == status
    assert station.gate_named_reply(None) == (None, "")


def test_the_audit_names_a_partial_read_not_a_better_margin():
    # A bigger margin does not make the read whole: the note still records the partial label.
    reply = {**GEN007_REPLY, "text_margin": 0.9}
    kept, note = station.gate_named_reply(dict(reply))
    assert kept == reply and "partial label read" in note
    shy = {**GEN007_REPLY, "text_best_score": 0.999}
    assert station.gate_named_reply(dict(shy))[1]


# --- the station look's two observations (review B1) -----------------------------------------
#
# A station target makes the duty announce the pad pose (the station node's world-state gate waits
# on it). That announcement used to republish the tray's last confirm, so the station node could
# accept the tray's stale needs_human/not_yet as the look's answer. The hint now carries no
# identity and is marked; the look's answer comes from a fresh identify call and is marked too.


def _stale_tray_observation():
    """Return the last tray confirm of an unnamed front, as the duty cached it (948's)."""
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=0), frame_id="world"),
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=-0.206, y=-0.681, z=0.631),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
            covariance=[0.0] * 36,
        ),
        source_object_id="sim:stock_gen_004_01",
        product_class=mapping.PRODUCT_CLASS_CAN,
        orientation=mapping.ORIENTATION_UPRIGHT,
        confidence=0.9,
        status=1,
        has_sku=False,
        sku="",
        identity_state=mapping.IDENTITY_UNKNOWN_PRODUCT,
        identity_evidence_kinds=[],
        identity_evidence_scores=[],
        identity_reason="needs_human: label budget spent",
        backend_name="wrist_rgbd_tray_confirm",
        backend_version="learned-1.0.0",
    )


def test_a_placed_hint_carries_the_pad_pose_and_no_tray_verdict():
    stale = _stale_tray_observation()
    hint = station.placed_hint(stale, -1.100, -0.800, 0.811)
    # The pad pose moves; everything the projection needs is kept.
    assert (hint.pose.pose.position.x, hint.pose.pose.position.y) == (-1.100, -0.800)
    assert hint.pose.pose.position.z == pytest.approx(0.811)
    # The tray z (0.631) never survives: a can on the pad is centred at 0.811, not at the tray.
    assert hint.pose.pose.position.z != pytest.approx(stale.pose.pose.position.z)
    assert hint.product_class == stale.product_class and hint.confidence == stale.confidence
    # The tray verdict is gone: no SKU, no unknown-product claim, no needs_human text.
    assert hint.has_sku is False and hint.sku == ""
    assert hint.identity_state == mapping.IDENTITY_NOT_ASSESSED
    assert hint.identity_evidence_kinds == [station.PLACED_HINT_KIND]
    assert hint.identity_evidence_scores == [0.0]
    assert "needs" not in hint.identity_reason
    # And the reference filter a station consumer uses rejects it outright.
    assert not station.is_station_verdict(
        hint.identity_evidence_kinds, hint.identity_evidence_scores
    )


def test_a_fresh_station_identify_is_marked_and_accepted():
    from restocker_perception.identity.scripted_service import scripted_reply  # noqa: PLC0415

    # The scripted ladder's identified answer for the second look of GEN-001.
    reply = scripted_reply(
        1, "GEN-001", {"GEN-001": "2000000000015"}, pending_looks=1, left_to_human=False
    )
    fields = mapping.identity_from_reply(
        _proposal(kind="disc", cls="can"),
        reply,
        {"2000000000015": mapping.SkuInfo("GEN-001", "cylinder", 0.033, 0.122)},
    )
    marked = station.mark_station_verdict(fields)
    assert marked["identity_evidence_kinds"][0] == station.STATION_LOOK_KIND
    assert marked["identity_evidence_scores"][0] == 1.0
    assert marked["sku"] == "GEN-001" and marked["has_sku"]
    assert station.is_station_verdict(
        marked["identity_evidence_kinds"], marked["identity_evidence_scores"]
    )


def test_the_stale_tray_verdict_cannot_answer_a_station_look():
    # The sequence the campaign hit: tray verdict cached -> station target -> hint published.
    stale = _stale_tray_observation()
    hint = station.placed_hint(stale, -1.100, -0.800, 0.811)
    assert not station.is_station_verdict(hint.identity_evidence_kinds)
    # Then the look's own identify answer (scripted: pending once, then named) is an answer.
    from restocker_perception.identity.scripted_service import scripted_reply  # noqa: PLC0415

    pending = scripted_reply(0, "GEN-001", {"GEN-001": "2000000000015"}, 1, False)
    pending_fields = station.mark_station_verdict(
        mapping.identity_from_reply(
            _proposal(kind="disc", cls="can"),
            pending,
            {"2000000000015": mapping.SkuInfo("GEN-001", "cylinder", 0.033, 0.122)},
        )
    )
    assert station.is_station_verdict(pending_fields["identity_evidence_kinds"])
    # "turn and look again", not a name
    assert pending_fields["identity_state"] == mapping.IDENTITY_NOT_ASSESSED


def test_a_named_partial_read_is_the_station_looks_answer():
    # A name the ladder made on a partial read (brand+flavour, the back panel) is the look's own
    # answer and is marked as such; it reaches the station as a name, not a hint or a timeout.
    kept, note = station.gate_named_reply(dict(WHOLE_LABEL_REPLY))
    assert note == ""
    fields = station.mark_station_verdict(
        mapping.identity_from_reply(
            _proposal(kind="disc", cls="can", radius=0.033, height=0.122), kept, SKU_MAP
        )
    )
    assert station.is_station_verdict(fields["identity_evidence_kinds"])
    assert fields["identity_state"] == mapping.IDENTITY_IDENTIFIED and fields["has_sku"]


def test_the_station_target_announces_a_hint_and_cancels_its_claim():
    # Source-level guard for review B1: the station target must not go through the tray announce
    # path, and a cancelled target must release the assigner's claim like the replace path does.
    from pathlib import Path  # noqa: PLC0415

    source = (
        Path(__file__).resolve().parent.parent / "restocker_perception" / "tray" / "node.py"
    ).read_text()
    start = source.index("def _on_station_target")
    end = source.index("def _on_replaced")
    body = source[start:end]
    assert "_announce_station_hint(" in body
    assert "_announce_placed(" not in body
    final = body.split("if message.is_final", 1)[1]
    # A finalized station target retires the handle (settle_move would leave it at the pad).
    assert "retire(" in final and "settle_move(" not in final
    # CMB-126 B14: a station look starts a fresh ladder state per face; the tray target does not.
    station_serve = source[source.index("def _serve_station(") : source.index("def _request(")]
    assert "force_reset=True" in station_serve
    tray_serve = source[source.index("def _serve_target(") : source.index("def _serve_station(")]
    assert "force_reset" not in tray_serve


def test_a_station_target_for_a_can_announces_the_pad_z_not_the_tray_z():
    # The live rerun announced the tray z (0.631) for a can whose pad centre is 0.811, so the
    # world-state gate and the discard source envelope saw a tray product embedded in the pad.
    stale = _stale_tray_observation()  # a can at the tray, centre z 0.631
    assert stale.pose.pose.position.z == pytest.approx(0.631)
    message = _station_message(
        handle=stale.source_object_id, placed=(-1.100, -0.800, 0.811), tolerance=0.05, budget=8.0
    )
    hint = station.station_hint_for(stale, message, tray_floor_z=0.570, pad_floor_z=0.750)
    assert (hint.pose.pose.position.x, hint.pose.pose.position.y) == (-1.100, -0.800)
    assert hint.pose.pose.position.z == pytest.approx(0.811)  # the target's own pad centre
    assert hint.identity_evidence_kinds == [station.PLACED_HINT_KIND]
    assert hint.has_sku is False and hint.sku == ""
    # A producer that leaves the target z unset still gets the pad: the can's 0.061 m above the
    # tray floor is carried onto the pad floor.
    for unset in (0.0, math.nan):
        fallback = station.station_hint_for(
            stale,
            _station_message(placed=(-1.100, -0.800, unset)),
            tray_floor_z=0.570,
            pad_floor_z=0.750,
        )
        assert fallback.pose.pose.position.z == pytest.approx(0.811, abs=0.001)
    assert station.announced_centre_z(math.nan, math.nan, 0.570, 0.750) == pytest.approx(0.750)


# --- a finalized station target frees the pad (CMB-126 attempt 15) ---------------------------
#
# When a station look's target is finalized its handle has left the pad. Ending its search with
# settle_move left the handle's reference at the pad, so the next product set down there was
# shadowed: 004_04's only candidate was the departed 004_01 and the second front never got a look.


def test_a_finalized_station_target_frees_the_pad_for_the_next_product():
    pad = (-1.100, -0.800)
    old, new = "sim:a", "sim:c"
    assigner = HandleAssigner(_manifest())
    assert assigner.expect_at(old, pad, 0.05)
    assert [o.source_object_id for o in assigner.assign([pad])] == [old]

    # The old behaviour reproduces the residual: settle_move keeps the reference at the pad, so
    # the next product's announcement cannot claim it.
    shadowed = HandleAssigner(_manifest())
    assert shadowed.expect_at(old, pad, 0.05)
    shadowed.assign([pad])
    shadowed.settle_move(old, pad)
    assert shadowed.expect_at(new, pad, 0.05)
    assert [o.source_object_id for o in shadowed.assign([pad])] == [old]  # 004_04 gets no look

    # Retiring the handle frees the pad: the new product is the one claimed.
    assert assigner.retire(old)
    assert assigner.retired() == {old}
    assert assigner.expect_at(new, pad, 0.05)
    out = assigner.assign([pad])
    assert [o.source_object_id for o in out] == [new]


def test_a_retired_handle_claims_nothing_until_announced_again():
    pad = (-1.100, -0.800)
    assigner = HandleAssigner(_manifest())
    assert assigner.expect_at("sim:a", pad, 0.05)
    assigner.assign([pad])
    # Idempotent, and it releases the search/placement state.
    assert assigner.retire("sim:a") and assigner.retire("sim:a")
    assert assigner.moving() == {}
    # A stale proposal at the pad is nobody's: the departed handle does not claim it.
    assert assigner.assign([pad]) == [None]
    # An announcement naming the handle again re-arms it (an aborted look left it on the pad).
    assert assigner.expect_at("sim:a", pad, 0.05)
    assert assigner.retired() == set()
    assert [o.source_object_id for o in assigner.assign([pad])] == ["sim:a"]
    # An unknown handle is refused by the same protection as the claim paths.
    assert not assigner.retire("sim:nope")
