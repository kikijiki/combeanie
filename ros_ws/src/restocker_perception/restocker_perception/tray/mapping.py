# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Proposal and ladder verdict to ObjectObservation fields, with no ROS import (CMB-117)."""
# The ladder answers IDENTIFIED / NOT_YET / NEEDS_HUMAN / UNKNOWN for one object key. The world
# state takes an identity as ``identity_state`` + ``has_sku`` + ``sku`` and refuses an UNKNOWN
# observation that carries a SKU or an IDENTIFIED one that does not. This module is the one place
# that maps one to the other:
#
#   IDENTIFIED, shape agrees   IDENTITY_IDENTIFIED with the lane SKU the registry product maps to
#   IDENTIFIED, shape differs  IDENTITY_UNKNOWN_PRODUCT, reason geometry_contradicts
#   NOT_YET                    IDENTITY_NOT_ASSESSED, no SKU: the survey looks again
#   NEEDS_HUMAN / UNKNOWN      IDENTITY_UNKNOWN_PRODUCT, no SKU, reason needs_human / unknown
#
# A verdict is evidence; the world state's write-once SKU decides. Nothing here is fitted.

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import yaml

from restocker_perception.proposals.geometry import CATALOGUE_CYLINDERS, Proposal, ProposalConfig

PRODUCT_CLASS_UNKNOWN = 0
PRODUCT_CLASS_CAN = 1
PRODUCT_CLASS_SMALL_BOTTLE = 2
PRODUCT_CLASS_LARGE_BOTTLE = 3
PRODUCT_CLASS_BOX = 4
ORIENTATION_UNKNOWN = 0
ORIENTATION_UPRIGHT = 1
IDENTITY_NOT_ASSESSED = 0
IDENTITY_IDENTIFIED = 1
IDENTITY_UNKNOWN_PRODUCT = 2
STATUS_IDENTIFIED = 0
STATUS_NOT_YET = 1
STATUS_NEEDS_HUMAN = 2
STATUS_UNKNOWN = 3
# Evidence entry on a pending (not yet named) observation: the camera azimuth change, degrees
# counter-clockwise seen from above, that would show the side the ladder wants to see next.
RELOOK_DELTA_KIND = "relook_azimuth_delta_deg"
UNMEASURED_ROTATION_VARIANCE = (2.0 * math.pi) ** 2 / 12.0
TRANSLATION_SIGMA_FLOOR_M = 0.003

_CLASS_CODES = {
    "can": PRODUCT_CLASS_CAN,
    "small_bottle": PRODUCT_CLASS_SMALL_BOTTLE,
    "large_bottle": PRODUCT_CLASS_LARGE_BOTTLE,
}
_NOMINAL_HEIGHT_M = {name: height for name, _, height in CATALOGUE_CYLINDERS}


@dataclass(frozen=True)
class SkuInfo:
    """What the registry product map says about one registered product."""

    lane_sku: str
    shape: str  # cylinder | box | other
    radius_m: float | None = None
    height_m: float | None = None


def load_sku_map(path: str | Path) -> dict[str, SkuInfo]:
    """``{registry product id: SkuInfo}`` from the YAML the setup step writes."""
    document = yaml.safe_load(Path(path).read_text())
    return {
        str(product_id): SkuInfo(
            str(row["sku"]),
            str(row["shape"]),
            None if row.get("radius_m") is None else float(row["radius_m"]),
            None if row.get("height_m") is None else float(row["height_m"]),
        )
        for product_id, row in document["products"].items()
    }


def product_class_of(proposal: Proposal) -> int:
    """Return the class code geometry supports: a catalogued cylinder, a box, or unknown."""
    if proposal.kind == "disc" and proposal.catalogue_class in _CLASS_CODES:
        return _CLASS_CODES[proposal.catalogue_class]
    if proposal.kind == "rect":
        return PRODUCT_CLASS_BOX
    return PRODUCT_CLASS_UNKNOWN


def pose_of(proposal: Proposal) -> tuple[float, float, float]:
    """Return the object's centre: the axis position, half a nominal height under the top."""
    nominal = _NOMINAL_HEIGHT_M.get(proposal.catalogue_class or "")
    if nominal is not None:
        z = proposal.top_z_m - nominal / 2.0
    else:
        z = proposal.top_z_m - proposal.height_m / 2.0
    return proposal.centre_world[0], proposal.centre_world[1], z


def pose_fields(proposal: Proposal, sample_count: int = 200) -> dict[str, Any]:
    """Class, orientation, pose and covariance of a proposal (the C++ backend's conventions)."""
    x, y, z = pose_of(proposal)
    floor_variance = TRANSLATION_SIGMA_FLOOR_M**2
    covariance = [0.0] * 36
    covariance[0] = covariance[7] = floor_variance + 1.0e-6 * 200.0 / max(sample_count, 1)
    covariance[14] = floor_variance + 4.0e-6
    covariance[21] = covariance[28] = covariance[35] = UNMEASURED_ROTATION_VARIANCE
    cylinder = proposal.kind == "disc" and proposal.catalogue_class in _CLASS_CODES
    return {
        "product_class": product_class_of(proposal),
        "orientation": ORIENTATION_UPRIGHT
        if proposal.kind in ("disc", "rect")
        else ORIENTATION_UNKNOWN,
        "position": (x, y, z),
        "covariance": covariance,
        "confidence": 0.9 if cylinder else 0.6,
    }


def _shape_contradicts(proposal: Proposal, info: SkuInfo, config: ProposalConfig) -> str | None:
    if proposal.kind == "disc":
        if info.shape != "cylinder":
            return f"a round top over a registered {info.shape}"
        if info.radius_m is not None and abs(proposal.radius_m - info.radius_m) > (
            config.catalogue_radius_tol_m
        ):
            return f"disc radius {proposal.radius_m:.3f} m, registered {info.radius_m:.3f} m"
        if info.height_m is not None and abs(proposal.height_m - info.height_m) > (
            config.catalogue_height_tol_m
        ):
            return f"disc height {proposal.height_m:.3f} m, registered {info.height_m:.3f} m"
    elif proposal.kind == "rect" and info.shape != "box":
        return f"a rectangular top over a registered {info.shape}"
    return None


def identity_from_reply(
    proposal: Proposal,
    reply: dict[str, Any] | None,
    sku_map: dict[str, SkuInfo],
    config: ProposalConfig | None = None,
) -> dict[str, Any]:
    """Map one ladder reply to ObjectObservation identity fields (None = no sidecar answer)."""
    config = config or ProposalConfig()

    def fields(state, sku, reason, kinds=(), scores=()):
        return {
            "has_sku": sku is not None,
            "sku": sku or "",
            "identity_state": state,
            "identity_evidence_kinds": list(kinds),
            "identity_evidence_scores": [float(s) for s in scores],
            "identity_reason": reason,
        }

    if reply is None or not reply.get("sidecar_available", False):
        return fields(IDENTITY_UNKNOWN_PRODUCT, None, "unknown: identity sidecar unavailable")
    status = int(reply["status"])
    if status == STATUS_NOT_YET:
        kinds, scores = [], []
        if reply.get("has_turn"):
            # Turning the product by t shows the unseen side; moving the camera round it by -t
            # shows the same side. The survey reads this entry to aim the next look.
            kinds.append(RELOOK_DELTA_KIND)
            scores.append(float(-float(reply["suggested_turn_deg"])))
        return fields(
            IDENTITY_NOT_ASSESSED, None, "not_yet: " + str(reply.get("reason", "")), kinds, scores
        )
    if status == STATUS_NEEDS_HUMAN:
        return fields(
            IDENTITY_UNKNOWN_PRODUCT, None, "needs_human: " + str(reply.get("reason", ""))
        )
    if status != STATUS_IDENTIFIED or not reply.get("has_sku"):
        return fields(IDENTITY_UNKNOWN_PRODUCT, None, "unknown: " + str(reply.get("reason", "")))
    product_id = str(reply["sku"])
    info = sku_map.get(product_id)
    if info is None:
        return fields(
            IDENTITY_UNKNOWN_PRODUCT, None, f"unknown: product {product_id} has no lane SKU"
        )
    contradiction = _shape_contradicts(proposal, info, config)
    if contradiction is not None:
        return fields(IDENTITY_UNKNOWN_PRODUCT, None, "geometry_contradicts: " + contradiction)
    return fields(
        IDENTITY_IDENTIFIED,
        info.lane_sku,
        str(reply.get("reason", "")),
        [str(reply.get("rung") or "ladder"), "geometry"],
        [1.0, 1.0],
    )


def ground_truth_identity(sku: str, shape: str = "") -> dict[str, Any]:
    """Return the ``ground_truth`` label-source identity: the manifest's SKU, flagged as such."""
    return {
        "has_sku": True,
        "sku": sku,
        "identity_state": IDENTITY_IDENTIFIED,
        "identity_evidence_kinds": ["ground_truth"],
        "identity_evidence_scores": [1.0],
        "identity_reason": "label source ground_truth",
    }


def pose_only_identity(reason: str = "not looked at") -> dict[str, Any]:
    """Return the fields of a position-and-shape observation with no identity claim."""
    return {
        "has_sku": False,
        "sku": "",
        "identity_state": IDENTITY_NOT_ASSESSED,
        "identity_evidence_kinds": [],
        "identity_evidence_scores": [],
        "identity_reason": reason,
    }


def crop_geometry(
    centre_px: tuple[float, float],
    range_m: float,
    focal_px: float,
    extent_m: float,
    radius_m: float,
    image_shape: tuple[int, int],
    margin: float = 1.2,
) -> tuple[tuple[int, int, int, int], float] | None:
    """
    Return a square crop around an object and its body half-width in crop pixels.

    The recorded views the ladder was measured on are squares of ``margin`` times the object's
    larger extent, and report the radius in those pixels; this restates that for a live frame.
    Returns ((x0, y0, x1, y1), half_width_px) or None when the crop would be too small.
    """
    side = crop_side_px(extent_m, focal_px, range_m, margin)
    cu, cv = centre_px
    x0, y0 = int(max(cu - side / 2.0, 0)), int(max(cv - side / 2.0, 0))
    x1 = int(min(cu + side / 2.0, image_shape[1]))
    y1 = int(min(cv + side / 2.0, image_shape[0]))
    if x1 - x0 < 24 or y1 - y0 < 24:
        return None
    half_width = (side / margin) * radius_m / extent_m
    return (x0, y0, x1, y1), float(half_width)


def crop_side_px(extent_m: float, focal_px: float, range_m: float, margin: float = 1.2) -> float:
    """Return the side of the square crop one object is read from, in pixels (unclamped)."""
    return margin * float(extent_m) * float(focal_px) / max(float(range_m), 1.0e-3)


def project_centre(
    point_xyz: tuple[float, float, float],
    camera_pose_world: tuple[float, ...],
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> tuple[float, float, float] | None:
    """
    Project a world point into one camera frame: absolute pixel ``(u, v)`` and z-depth in metres.

    ``camera_pose_world`` is the optical frame's pose (x, y, z, qx, qy, qz, qw), the same tuple
    ``CameraModel.pose_world`` carries. Returns None when the point is not in front of the camera.
    """
    x, y, z, qx, qy, qz, qw = (float(v) for v in camera_pose_world)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1.0e-9:
        return None
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    dx = float(point_xyz[0]) - x
    dy = float(point_xyz[1]) - y
    dz = float(point_xyz[2]) - z
    # local = R^T (p - eye), with R the optical frame's rotation.
    local_x = (
        (1.0 - 2.0 * (qy * qy + qz * qz)) * dx
        + 2.0 * (qx * qy + qz * qw) * dy
        + 2.0 * (qx * qz - qy * qw) * dz
    )
    local_y = (
        2.0 * (qx * qy - qz * qw) * dx
        + (1.0 - 2.0 * (qx * qx + qz * qz)) * dy
        + 2.0 * (qy * qz + qx * qw) * dz
    )
    local_z = (
        2.0 * (qx * qz + qy * qw) * dx
        + 2.0 * (qy * qz - qx * qw) * dy
        + (1.0 - 2.0 * (qx * qx + qy * qy)) * dz
    )
    if local_z <= 1.0e-6:
        return None
    return (fx * local_x / local_z + cx, fy * local_y / local_z + cy, local_z)


def crop_fits(
    centre_px: tuple[float, float],
    side_px: float,
    image_shape: tuple[int, int],
    margin_px: float = 0.0,
) -> tuple[bool, str]:
    """
    Whether the square crop around ``centre_px`` lies wholly inside the image.

    A crop the image edge cuts is a fragment of the product: ``crop_geometry`` clamps it, so the
    ladder reads whatever part survived the clamp and the verdict says nothing about the product.
    This is the question a caller must ask *before* spending a look on a viewpoint it does not
    control. Returns (True, "") when the square fits with ``margin_px`` to spare, else
    (False, reason) naming the edge and the shortfall.
    """
    cu, cv = float(centre_px[0]), float(centre_px[1])
    half = max(float(side_px), 0.0) / 2.0
    height, width = int(image_shape[0]), int(image_shape[1])
    if not (math.isfinite(cu) and math.isfinite(cv) and math.isfinite(half)):
        return False, "the projection is not finite"
    want = margin_px + half
    over = {
        "left": want - cu,
        "right": cu + want - width,
        "top": want - cv,
        "bottom": cv + want - height,
    }
    worst = max(over.items(), key=lambda item: item[1])
    if worst[1] > 0.0:
        return False, (
            f"the crop ({int(side_px)} px square at u={cu:.1f}, v={cv:.1f}) leaves the "
            f"{worst[0]} edge of the {width}x{height} image by {worst[1]:.0f} px"
        )
    return True, ""


def azimuth_deg(camera_xy: tuple[float, float], object_xy: tuple[float, float]) -> float:
    """Return the camera's bearing from the object, degrees in [0, 360), world frame."""
    return (
        math.degrees(math.atan2(camera_xy[1] - object_xy[1], camera_xy[0] - object_xy[0])) % 360.0
    )


def guidance_summary(reply: dict[str, Any] | None) -> str:
    """Format the ladder's close-view guidance (what it saw and advised) as a log field."""
    if reply is None:
        return "no reply"
    facing = f"{reply['estimated_facing_deg']:.0f}" if reply.get("has_facing") else "-"
    turn = f"{reply['suggested_turn_deg']:.1f}" if reply.get("has_turn") else "-"
    return (
        f"kind={reply.get('guidance_kind') or '-'} facing={facing} "
        f"face={reply.get('visible_face') or '-'} turn={turn} "
        f"low_conf={'yes' if reply.get('facing_low_confidence') else 'no'} "
        f"look={reply.get('look_index', '-')}"
    )


def within_future_gap(image_stamp_s: float, latest_transform_s: float, max_gap_s: float) -> bool:
    """
    Whether an image stamped after the newest transform may use that transform (CMB-117B).

    The camera transform is published at the joint-state rate, so a still arm's newest transform is
    often 20-30 ms older than the image; a lookup at the image stamp then refuses it as an
    extrapolation. Within `max_gap_s` the arm cannot have moved enough to matter for a settled
    view.
    """
    gap = image_stamp_s - latest_transform_s
    return math.isfinite(gap) and -1e-9 <= gap <= max_gap_s
