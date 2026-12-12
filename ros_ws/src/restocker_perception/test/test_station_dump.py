# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""The station look's diagnostic dump (CMB-126): the record the next run is read from."""

import json
import math
from types import SimpleNamespace

import numpy as np
import pytest
from restocker_perception.proposals.geometry import Proposal, station_surface
from restocker_perception.tray import mapping, station_dump

PAD = station_surface()
# The station's set-down stance from the CMB-126 pilot (look_01_02.json): level boresight, the
# product 147 px above the frame.
VIEW = (-1.100, -0.576001, 0.973, 0.7071068, 0.0, -0.0, 0.7071068)
INTR = {"fx": 702.0, "fy": 702.0, "cx": 640.0, "cy": 360.0}
IMAGE = (720, 1280)
CAN = Proposal(
    proposal_id=1,
    surface="station",
    kind="disc",
    centre_world=(-1.10016, -0.80032),
    top_z_m=0.87186,
    height_m=0.12186,
    radius_m=0.03217,
    area_m2=0.0033,
    n_pixels=90,
    bbox=(600, 0, 680, 40),
    catalogue_class="can",
)
HANDLE = SimpleNamespace(source_object_id="sim:stock_gen_004_01")


def _optical_pose(eye, aim):
    """Return an upright optical pose from ``eye`` to ``aim``: image-right +X, down -Z."""
    boresight = (aim - eye) / np.linalg.norm(aim - eye)
    right = np.cross(np.array([0.0, 0.0, 1.0]), boresight)
    right = right / np.linalg.norm(right)
    down = np.cross(boresight, right)
    rotation = np.column_stack([right, down, boresight])
    trace = float(np.trace(rotation))
    w = math.sqrt(max(1.0 + trace, 0.0)) / 2.0
    x = (rotation[2, 1] - rotation[1, 2]) / (4.0 * w)
    y = (rotation[0, 2] - rotation[2, 0]) / (4.0 * w)
    z = (rotation[1, 0] - rotation[0, 1]) / (4.0 * w)
    return (*eye, x, y, z, w)


def _record(chosen=None, crop=None, stage="waiting", reason=""):
    candidates = [
        station_dump.candidate_record(CAN, HANDLE, 0.2766, INTR, VIEW),
    ]
    return station_dump.look_record(
        stage=stage,
        handle=HANDLE.source_object_id,
        target_xyz=(-1.10, -0.80, 0.75),
        claim_radius_m=0.06,
        look_budget=8,
        pad=PAD,
        camera_pose_world=VIEW,
        intr=INTR,
        image_shape=IMAGE,
        settled=True,
        reason=reason,
        candidates=candidates,
        chosen=chosen,
        crop=crop,
    )


def test_the_dumps_projection_agrees_with_the_one_the_request_uses():
    dump = station_dump.project_point(mapping.pose_of(CAN), VIEW, INTR)
    request = mapping.project_centre(mapping.pose_of(CAN), VIEW, 702.0, 702.0, 640.0, 360.0)
    assert request is not None
    assert dump["u"] == pytest.approx(request[0], abs=1.0e-9)
    assert dump["v"] == pytest.approx(request[1], abs=1.0e-9)
    assert dump["depth_m"] == pytest.approx(request[2], abs=1.0e-9)


def test_a_candidate_record_carries_the_pad_proposal_the_pixel_and_the_edges():
    record = station_dump.candidate_record(CAN, HANDLE, 0.2766, INTR, VIEW)
    assert record["handle"] == HANDLE.source_object_id
    assert record["surface"] == "station" and record["kind"] == "disc"
    assert record["catalogue_class"] == "can" and record["shape_class"] == "cylinder"
    assert record["pose_of"][2] == pytest.approx(0.81086, abs=1.0e-5)
    assert record["u"] == pytest.approx(639.5, abs=1.0)
    assert record["v"] == pytest.approx(-146.6, abs=1.0)
    assert record["depth_m"] == pytest.approx(0.2243, abs=0.002)
    assert record["radius_m"] == pytest.approx(0.03217, abs=1.0e-5)


def test_a_record_names_the_pad_and_flags_a_crop_the_frame_cut():
    chosen = station_dump.candidate_record(CAN, HANDLE, 0.2766, INTR, VIEW)
    record = _record(
        chosen=chosen,
        crop={
            "box": [411, 0, 867, 81],
            "side_px_requested": 457.0,
            "side_px_cut": [456, 81],
            "clipped": True,
            "half_width_px": 100.5,
            "image_shape": [720, 1280],
        },
    )
    assert record["pad"]["name"] == "station"
    assert record["pad"]["floor_a"] == pytest.approx(0.75)
    assert record["target"] == [-1.10, -0.80, 0.75]
    assert record["camera_azimuth_deg"] == pytest.approx(90.0, abs=0.01)
    # The product's own centre is 147 px above the top edge, and the crop is clamped to 456x81.
    assert record["centred"] is False
    assert record["centre_off_frame_px"] is True
    assert record["clipped"] is True
    assert record["edge_distance_px"]["top"] == pytest.approx(-146.6, abs=1.0)
    assert record["crop"]["side_px_cut"] == [456, 81]


def test_a_good_view_is_not_flagged_and_carries_the_verdict(tmp_path):
    pytest.importorskip("cv2")
    eye = np.array([-1.100, -0.593, 1.003])
    aim = np.array([CAN.centre_world[0], CAN.centre_world[1], 0.81086])
    good_view = _optical_pose(eye, aim)
    chosen = station_dump.candidate_record(CAN, HANDLE, 0.30, INTR, good_view)
    record = _record(chosen=chosen, stage="served")
    record["camera_pose_world"] = [round(float(v), 6) for v in good_view]
    assert record["centred"] is True and not record["clipped"]

    np.random.seed(0)
    crop = np.random.randint(0, 255, (64, 64, 3), dtype=np.uint8)
    full = np.random.randint(0, 255, (IMAGE[0], IMAGE[1], 3), dtype=np.uint8)
    paths = station_dump.write_record(tmp_path, "look_01_02", record, full_rgb=full, crop_rgb=crop)
    assert len(paths) == 3 and all(path.endswith((".json", ".png")) for path in paths)
    on_disk = json.loads((tmp_path / "look_01_02.json").read_text())
    assert on_disk["handle"] == HANDLE.source_object_id

    station_dump.append_verdict(
        record,
        {
            "status": 1,
            "sku": "",
            "reason": "not_yet: no rung named the product",
            "suggested_turn_deg": float("nan"),
            "look_index": 3,
            "latency_s": 11.7,
        },
    )
    station_dump.write_record(tmp_path, "look_01_02", record)
    on_disk = json.loads((tmp_path / "look_01_02.json").read_text())
    assert on_disk["verdict"]["status"] == 1
    assert on_disk["verdict"]["suggested_turn_deg"] is None  # NaN never reaches JSON
    assert on_disk["verdict"]["look_index"] == 3


def test_a_record_without_a_chosen_proposal_is_still_written(tmp_path):
    record = _record(reason="sim:a is not proposed at the pad")
    paths = station_dump.write_record(tmp_path, "look_00_01", record)
    assert len(paths) == 1
    on_disk = json.loads((tmp_path / "look_00_01.json").read_text())
    assert on_disk["stage"] == "waiting"
    assert on_disk["reason"] == "sim:a is not proposed at the pad"
    assert on_disk["candidates"][0]["handle"] == HANDLE.source_object_id
    assert "chosen" not in on_disk


def test_the_projection_refuses_a_point_behind_the_camera():
    behind = (*VIEW[:3], *VIEW[3:])
    assert (
        station_dump.project_point((behind[0], behind[1] + 0.5, behind[2]), VIEW, INTR)["depth_m"]
        <= 0.0
    )
    # mapping.project_centre returns None rather than a mirrored pixel.
    assert (
        mapping.project_centre(
            (behind[0], behind[1] + 0.5, behind[2]), VIEW, 702.0, 702.0, 640.0, 360.0
        )
        is None
    )
