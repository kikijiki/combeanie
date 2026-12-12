# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""The inspection station's look request on the learned tray duty (CMB-126). No ROS import."""
# A station step is one confirm look of the product the arm has just set down on the fixed,
# always-empty pad: the station cycle names the handle and the pad point, the duty claims the
# handle at that point and asks the ladder once. It is the tray confirm target with the handle and
# a look budget attached.
#
# Wire format: TrayProductReplaced on ``DEFAULT_TARGET_TOPIC`` (the frozen interface has no station
# message, and TrayProductReplaced already carries a handle and a point):
#
#   source_object_id   the instance handle to find and (re-)ask
#   placed             the target point in the planning frame (the pad centre)
#   placed_tolerance_m how near the pad point the handle may be claimed (expect_at's radius)
#   expect_within_m    the look budget, in looks; unused by the tray replace path, which selects
#                      expect_at from placed_tolerance_m > 0. Zero or negative takes the node's
#                      configured station budget.
#   is_final           true cancels the pending station target (the station cycle aborted)
#
# The station cycle publishes one message per look. A finished handle (a cached verdict that is
# final) is re-opened: the ladder service drops a key when it answers finally, so the next ask is
# a clean sweep. ``max_relooks`` on IdentifyObject counts looks *after* the first, hence one less
# than the look budget: publish the whole sweep's budget (8) on every step, not the looks that are
# left, or the ladder's budget is spent before the sweep is.
#
# The verdict comes back as the ordinary ObjectObservation on the confirm topic:
# IDENTITY_IDENTIFIED is a match, IDENTITY_NOT_ASSESSED means not yet (turn and look again),
# IDENTITY_UNKNOWN_PRODUCT means no match (identity_reason says why). The suggested product turn is
# the negated ``identity_evidence_scores`` entry whose kind is
# ``relook_azimuth_delta_deg``: the tray path reads that number as a camera offset, so the station
# turns the product by minus the score.
#
# TWO THINGS ON ONE TOPIC. The station target also makes the duty announce the pad pose, because
# the station node's world-state gate waits on the product being there. That announcement is a
# *pose hint*: no identity, no SKU, and marked ``station_placed_hint`` in
# ``identity_evidence_kinds`` (``placed_hint``). The look's own answer is marked
# ``station_look`` (``mark_station_verdict``) and comes only from a fresh identify call for that
# look. A consumer reading look answers must accept only ``station_look``: a hint carries the
# *tray's* verdict otherwise and can answer the look before the ladder has (review B1).
#
# WRONG NAME (CMB-126, 2026-12-12). The station named GEN-007 (registered) on a GEN-008 bottle
# (unregistered, the registered look-alike twin): the reader read the brand and the kind band but
# not the flavour that tells them apart, and "coconut" is no registered product's word, so nothing
# contradicted GEN-007. A station name therefore has to rest on the *whole* label — every word of
# the named product read in one look (``text_best_score`` 1.0) — which is the only way a partial
# read cannot stand in for the flavour. A name that fails this is demoted to "not yet" (no SKU) so
# the cycle turns to another face, and an unregistered product stays unresolved.
# See evidence/cmb-126-station/WRONG-NAME.md.

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
import math
from typing import Any

DEFAULT_TARGET_TOPIC = "/perception/station_confirm_target"
DEFAULT_LOOK_BUDGET = 8
DEFAULT_CLAIM_RADIUS_M = 0.03
# IdentifyObject.max_relooks is int8; a budget is at most one look plus the largest relook count.
MAX_LOOK_BUDGET = 128
# Two camera poses this close are the same viewpoint: a look refused from one of them is not tried
# again until the arm has actually moved somewhere else.
SAME_VIEW_TRANSLATION_M = 0.005
SAME_VIEW_ROTATION_DEG = 2.0
# A station name must read every word of the named product's label. The registered look-alike
# twins in this catalogue differ only in their flavour word, so a name carried by the shared
# brand/kind words alone cannot show that the flavour was read (CMB-126 wrong name: GEN-007 named
# on a GEN-008 bottle on "daltara"+"tea", score 0.529).
STATION_MIN_TEXT_SCORE = 1.0
# The statuses of IdentifyObject.srv.
STATUS_IDENTIFIED = 0
STATUS_NOT_YET = 1
# What a station look puts on the confirm topic, marked in
# ObjectObservation.identity_evidence_kinds so a consumer can tell the two apart. The pad pose the
# world-state gate waits on is a *hint*: it carries no identity and must never answer a look. The
# look's own answer comes from a fresh identify call and is marked ``STATION_LOOK_KIND``. A tray
# observation carries neither.
PLACED_HINT_KIND = "station_placed_hint"
STATION_LOOK_KIND = "station_look"
PLACED_HINT_REASON = "placed hint: pose only"


@dataclass(frozen=True)
class StationTarget:
    """One station look: where the product is, which handle, and how many looks it may take."""

    x: float
    y: float
    z: float
    handle: str
    claim_radius_m: float
    look_budget: int


def target_from_message(
    message: Any,
    *,
    default_budget: int = DEFAULT_LOOK_BUDGET,
    default_claim_radius_m: float = DEFAULT_CLAIM_RADIUS_M,
) -> StationTarget | None:
    """
    Read one station target message, or None when it names no handle or no usable point.

    Duck-typed on the TrayProductReplaced fields so the rule can be tested with no ROS import.
    """
    handle = str(message.source_object_id)
    if bool(getattr(message, "is_final", False)):
        # is_final is the station cycle's cancel: there is no look to take.
        return None
    if not handle:
        return None
    x, y, z = (float(message.placed.x), float(message.placed.y), float(message.placed.z))
    if not all(math.isfinite(value) for value in (x, y, z)):
        return None
    radius = float(message.placed_tolerance_m)
    if not math.isfinite(radius) or radius <= 0.0:
        radius = float(default_claim_radius_m)
    requested = float(message.expect_within_m)
    budget = (
        int(round(requested))
        if math.isfinite(requested) and requested > 0.0
        else int(default_budget)
    )
    return StationTarget(
        x=x,
        y=y,
        z=z,
        handle=handle,
        claim_radius_m=radius,
        look_budget=max(1, min(budget, MAX_LOOK_BUDGET)),
    )


def max_relooks(look_budget: int) -> int:
    """Return the IdentifyObject ``max_relooks`` that grants ``look_budget`` looks in all."""
    return max(0, min(int(look_budget) - 1, MAX_LOOK_BUDGET - 1))


def reopens_finished(cached_final: bool, *, station: bool) -> bool:
    """
    Whether this look asks the ladder even though the handle already has a final verdict.

    A station step may always ask again: the cycle's whole point is to re-read the product after a
    turn, so a cached final verdict must not short-circuit it. The tray path keeps reusing its
    final verdict.
    """
    return bool(station) or not bool(cached_final)


def gate_named_reply(
    reply: dict[str, Any] | None,
    *,
    min_text_score: float = STATION_MIN_TEXT_SCORE,
) -> tuple[dict[str, Any] | None, str]:
    """
    Accept, demote or pass through one ladder reply for a *station* look.

    Returns ``(reply, refusal)``. ``refusal`` is empty when the reply stands. A text name is
    accepted only when the look read every word of the named product's label
    (``text_best_score`` 1.0): the registered look-alike twins in this catalogue differ only in
    their flavour word, so a name carried by the shared brand/kind words alone cannot show that
    the flavour was read — and an *unregistered* twin's flavour is no registered product's word,
    so nothing contradicts the registered twin (CMB-126 named GEN-007 on a GEN-008 bottle on
    "daltara"+"tea"). Such a name is demoted to NOT_YET with no SKU and no rung, which the station
    reads as "turn and look again". A barcode name is exact identity and stands; every non-name
    status passes through unchanged, and the tray path does not call this at all.
    """
    if reply is None:
        return None, ""
    status = int(reply.get("status", STATUS_NOT_YET))
    if status != STATUS_IDENTIFIED or not reply.get("has_sku"):
        return reply, ""
    rung = str(reply.get("rung") or "")
    if rung == "barcode":
        return reply, ""
    score = reply.get("text_best_score")
    score = (
        float(score) if isinstance(score, (int, float)) and math.isfinite(float(score)) else 0.0
    )
    if score + 1.0e-9 >= float(min_text_score):
        return reply, ""
    best = str(reply.get("text_best_sku") or reply.get("sku") or "?")
    refusal = (
        f"station: name refused, partial label read (text score {score:.3f} < "
        f"{float(min_text_score):.2f}, best {best}, matched "
        f"{list(reply.get('text_matched') or [])}); the flavour that separates a look-alike was "
        f"not read"
    )
    demoted = dict(reply)
    demoted.update(
        {
            "status": STATUS_NOT_YET,
            "has_sku": False,
            "sku": "",
            "has_gtin": False,
            "gtin": "",
            "rung": "",
            "reason": refusal,
        }
    )
    return demoted, refusal


def same_view(
    left: Sequence[float],
    right: Sequence[float],
    translation_m: float = SAME_VIEW_TRANSLATION_M,
    rotation_deg: float = SAME_VIEW_ROTATION_DEG,
) -> bool:
    """
    Whether two optical-frame poses are the same viewpoint (within the given tolerances).

    A station look that is refused because the product is not framed is not retried from the same
    pose; when the arm moves (a release, a retreat, the next carry) the new pose is judged afresh.
    """
    if len(left) != 7 or len(right) != 7:
        return False
    if not all(math.isfinite(float(v)) for v in left + right):
        return False
    if math.dist(left[:3], right[:3]) > translation_m:
        return False
    dot = sum(float(a) * float(b) for a, b in zip(left[3:], right[3:], strict=True))
    norms = math.sqrt(sum(float(v) ** 2 for v in left[3:])) * math.sqrt(
        sum(float(v) ** 2 for v in right[3:])
    )
    if norms <= 1.0e-12:
        return False
    cosine = max(-1.0, min(1.0, dot / norms))
    return math.degrees(2.0 * math.acos(abs(cosine))) <= rotation_deg


def placed_hint(observation, placed_x: float, placed_y: float, placed_z: float):
    """
    Return a pose-only copy of one observation, for announcing where the arm set a product down.

    The hint's job is the world state's pad gate: it must move the product's pose and say nothing
    else. Carrying the last tray verdict here let a station look answer with the tray's stale
    needs_human/not_yet (review B1), so the copy clears every identity field and marks itself
    ``PLACED_HINT_KIND``; a consumer that reads look answers must reject it. Geometry, class,
    orientation and covariance are kept, because the world state's projection needs them.
    """
    import copy  # noqa: PLC0415 - only the announce path copies a message

    from restocker_perception.tray import mapping  # noqa: PLC0415 - avoid a cycle at import

    hint = copy.deepcopy(observation)
    hint.pose.pose.position.x = float(placed_x)
    hint.pose.pose.position.y = float(placed_y)
    # The placed point is the pad's, z included: keeping the tray z would put the product below
    # the pad, and the world state's gate and the discard's source envelope would project a tray
    # product embedded in the station.
    hint.pose.pose.position.z = float(placed_z)
    hint.has_sku = False
    hint.sku = ""
    hint.identity_state = mapping.IDENTITY_NOT_ASSESSED
    hint.identity_evidence_kinds = [PLACED_HINT_KIND]
    hint.identity_evidence_scores = [0.0]
    hint.identity_reason = PLACED_HINT_REASON
    return hint


def mark_station_verdict(fields: dict[str, Any]) -> dict[str, Any]:
    """
    Mark one station look's mapped identity fields as the look's own answer.

    The answer comes from a fresh identify call for this look; the marker is what lets the station
    node accept it and ignore a posed hint or a periodic tray publish of the same handle.
    """
    marked = dict(fields)
    kinds = list(fields.get("identity_evidence_kinds") or [])
    scores = [float(score) for score in fields.get("identity_evidence_scores") or []]
    marked["identity_evidence_kinds"] = [STATION_LOOK_KIND, *kinds]
    marked["identity_evidence_scores"] = [1.0, *scores]
    return marked


def is_station_verdict(kinds: Sequence[str], scores: Sequence[float] = ()) -> bool:
    """
    Whether an observation's evidence marks it as a station look's answer.

    The reference filter for the production station node (their look() takes the newest
    observation of the handle after the announcement): a placed hint, a tray confirm or a periodic
    tray publish is not an answer. ``scores`` is accepted for symmetry with the paired message
    fields and is not inspected.
    """
    del scores  # the marker is a kind, not a score
    return STATION_LOOK_KIND in list(kinds) and PLACED_HINT_KIND not in list(kinds)


def announced_centre_z(
    placed_z: float,
    last_centre_z: float,
    tray_floor_z: float,
    pad_floor_z: float,
) -> float:
    """
    Return the product centre z to announce on the pad.

    The station target's own ``placed.z`` (pad top plus half the product) is authoritative. If a
    producer leaves it unset, the product's height above the tray floor it was read on is carried
    onto the pad floor instead, so the hint never falls back to the tray's absolute z (the live
    rerun announced 0.631 for a can whose pad centre is 0.811 and the world state saw a tray
    product embedded in the pad).
    """
    if math.isfinite(placed_z) and placed_z > pad_floor_z:
        return float(placed_z)
    lifted = float(last_centre_z) - float(tray_floor_z)
    if not math.isfinite(lifted) or lifted <= 0.0:
        return float(pad_floor_z)
    return float(pad_floor_z) + lifted


def station_hint_for(
    observation,
    message,
    *,
    tray_floor_z: float,
    pad_floor_z: float,
):
    """
    Return the pose hint for one station target message: pad x/y/z, no identity.

    ``observation`` is the handle's last confirm (geometry, class and covariance are kept);
    ``message`` is the station target (duck-typed on ``placed``). The x/y are the message's placed
    point (the announcement may carry the tray origin for its own move test; this is the pad).
    """
    placed = message.placed
    z = announced_centre_z(
        float(placed.z),
        float(observation.pose.pose.position.z),
        float(tray_floor_z),
        float(pad_floor_z),
    )
    return placed_hint(observation, float(message.placed.x), float(message.placed.y), z)
