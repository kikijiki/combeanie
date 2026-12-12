# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Diagnostic dump of one station look (CMB-126): what the ladder was fed, and from where."""
# The station pilot answered "not yet" on every look of a product it turned through 360 degrees.
# This module exists so the next run can say *why* with the exact frame the ladder read, instead
# of inferring it from the verdict. It is off unless ``station_dump_dir`` (or
# ``RESTOCKER_STATION_DUMP_DIR``) names a directory; nothing here runs on the shipped path.
#
# One look writes one JSON record and, once served, the full colour frame and the exact crop sent
# to the ladder: ``<look>_<frame>.json``, ``<look>_<frame>_full.png``, ``<look>_<frame>_crop.png``.
# The record carries the pad surface, the target point, every close proposal, the chosen
# proposal's own numbers, the projection (u, v, depth), the crop box and half-width, and — after
# the service answers — the verdict. Pure values in, files out; no ROS import, so the record can
# be built and asserted in a test.

from __future__ import annotations

from collections.abc import Sequence
import json
import math
from pathlib import Path
from typing import Any

import numpy as np


def project_point(
    point_xyz: Sequence[float],
    camera_pose_world: Sequence[float],
    intr: dict[str, float],
) -> dict[str, float]:
    """Project a world point into the camera image: pixel centre and z-depth in metres."""
    x, y, z, qx, qy, qz, qw = [float(v) for v in camera_pose_world]
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    rotation = np.array(
        [
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ]
    )
    local = rotation.T @ (np.array([float(v) for v in point_xyz]) - np.array([x, y, z]))
    depth = float(local[2])
    if depth <= 1.0e-6:
        return {"u": math.nan, "v": math.nan, "depth_m": depth}
    return {
        "u": float(intr["fx"] * local[0] / depth + intr["cx"]),
        "v": float(intr["fy"] * local[1] / depth + intr["cy"]),
        "depth_m": depth,
    }


def candidate_record(
    proposal: Any,
    handle: Any,
    distance: float,
    intr: dict[str, float],
    camera_pose_world: Sequence[float],
) -> dict[str, Any]:
    """One close proposal as the station path saw it, with its pixel projection and edges."""
    from restocker_perception.tray import mapping  # noqa: PLC0415 - avoid a cycle at import

    pose = mapping.pose_of(proposal)
    pixel = project_point(pose, camera_pose_world, intr)
    record = {
        "handle": handle.source_object_id if handle is not None else "",
        "surface": proposal.surface,
        "kind": proposal.kind,
        "catalogue_class": proposal.catalogue_class or "",
        "shape_class": proposal.shape_class,
        "centre_world": [round(float(v), 5) for v in proposal.centre_world],
        "pose_of": [round(float(v), 5) for v in pose],
        "top_z_m": round(float(proposal.top_z_m), 5),
        "height_m": round(float(proposal.height_m), 5),
        "radius_m": round(float(proposal.radius_m), 5),
        "area_m2": round(float(proposal.area_m2), 6),
        "n_pixels": int(proposal.n_pixels),
        "bbox": [int(v) for v in proposal.bbox],
        "disc_rms_m": None
        if proposal.disc_rms_m is None
        else round(float(proposal.disc_rms_m), 6),
        "distance_m": round(float(distance), 5),
        **{
            key: (None if value is None else round(float(value), 5))
            for key, value in pixel.items()
        },
    }
    if proposal.size_m is not None:
        record["size_m"] = [round(float(v), 5) for v in proposal.size_m]
    if proposal.yaw_rad is not None:
        record["yaw_rad"] = round(float(proposal.yaw_rad), 5)
    return record


def look_record(
    *,
    stage: str,
    handle: str,
    target_xyz: Sequence[float],
    claim_radius_m: float,
    look_budget: int,
    pad: Any,
    camera_pose_world: Sequence[float],
    intr: dict[str, float],
    image_shape: Sequence[int],
    settled: bool,
    reason: str = "",
    candidates: Sequence[dict[str, Any]] = (),
    chosen: dict[str, Any] | None = None,
    crop: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Return the numbers behind one station look attempt (``stage`` waiting or served)."""
    height, width = int(image_shape[0]), int(image_shape[1])
    record: dict[str, Any] = {
        "stage": stage,
        "handle": handle,
        "target": [round(float(v), 5) for v in target_xyz],
        "claim_radius_m": round(float(claim_radius_m), 5),
        "look_budget": int(look_budget),
        "pad": {
            "name": pad.name,
            "x_range": [round(float(v), 5) for v in pad.x_range],
            "y_range": [round(float(v), 5) for v in pad.y_range],
            "floor_a": round(float(pad.floor_a), 5),
            "floor_b": round(float(pad.floor_b), 5),
            "max_height_m": round(float(pad.max_height_m), 5),
        },
        "camera_pose_world": [round(float(v), 6) for v in camera_pose_world],
        "camera_azimuth_deg": round(
            float(
                math.degrees(
                    math.atan2(
                        camera_pose_world[1] - float(target_xyz[1]),
                        camera_pose_world[0] - float(target_xyz[0]),
                    )
                )
            )
            % 360.0,
            3,
        ),
        "intrinsics": {key: round(float(value), 4) for key, value in intr.items()},
        "image": {"width": width, "height": height},
        "settled": bool(settled),
        "reason": reason,
        "candidates": list(candidates),
    }
    if chosen is not None:
        centre_u = float(chosen.get("u", math.nan))
        centre_v = float(chosen.get("v", math.nan))
        record["chosen"] = chosen
        inside = (
            math.isfinite(centre_u)
            and math.isfinite(centre_v)
            and 0.0 <= centre_u <= width
            and 0.0 <= centre_v <= height
        )
        record["centred"] = bool(inside)
        record["edge_distance_px"] = {
            "left": None if not math.isfinite(centre_u) else round(centre_u, 1),
            "right": None if not math.isfinite(centre_u) else round(width - centre_u, 1),
            "top": None if not math.isfinite(centre_v) else round(centre_v, 1),
            "bottom": None if not math.isfinite(centre_v) else round(height - centre_v, 1),
        }
        record["centre_off_frame_px"] = bool(
            math.isfinite(centre_u)
            and math.isfinite(centre_v)
            and (centre_u < 0.0 or centre_u > width or centre_v < 0.0 or centre_v > height)
        )
        record["clipped"] = not inside
    if crop is not None:
        record["crop"] = crop
        record["clipped"] = bool(crop.get("clipped", record.get("clipped", False)))
    return record


def append_verdict(record: dict[str, Any], verdict: dict[str, Any]) -> dict[str, Any]:
    """Attach the ladder's answer to a served-look record (the same dict, updated)."""
    record["verdict"] = {
        key: (None if isinstance(value, float) and math.isnan(value) else value)
        for key, value in verdict.items()
    }
    return record


def write_record(
    directory: str | Path,
    name: str,
    record: dict[str, Any],
    *,
    full_rgb: np.ndarray | None = None,
    crop_rgb: np.ndarray | None = None,
) -> list[str]:
    """Write ``<name>.json`` and, when given, ``<name>_full.png`` / ``<name>_crop.png``."""
    root = Path(directory)
    root.mkdir(parents=True, exist_ok=True)
    written: list[str] = []
    json_path = root / f"{name}.json"
    json_path.write_text(json.dumps(record, indent=1, sort_keys=True), encoding="utf-8")
    written.append(str(json_path))
    if full_rgb is not None or crop_rgb is not None:
        import cv2  # noqa: PLC0415 - only the diagnostic path pays for it

        if full_rgb is not None:
            path = root / f"{name}_full.png"
            cv2.imwrite(str(path), full_rgb[..., ::-1])
            written.append(str(path))
        if crop_rgb is not None:
            path = root / f"{name}_crop.png"
            cv2.imwrite(str(path), crop_rgb[..., ::-1])
            written.append(str(path))
    return written
