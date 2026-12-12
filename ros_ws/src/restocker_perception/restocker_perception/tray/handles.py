# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Instance handles for tray proposals, from the scenario manifest by pose (CMB-ADR-0022)."""
# A handle (``source_object_id``) names one physical object across looks so the world state can
# track it and the identity ladder can accumulate looks under one key. It is not an identity: it
# says nothing about which product the object is, and it reads the manifest's declared stocking
# positions, so it exists only in a simulated cell (a camera cannot see a Gazebo model name). This
# is the C++ ``ObservationIdentityAssigner``'s pose rule without its class rule: a proposal's class
# is geometry, not a name, so the gate is the position alone. A proposal takes the instance whose
# reference position is nearest within ``association_radius_m`` and clear of the runner-up by
# ``ambiguity_margin_m``; two proposals claiming one instance are both refused. The reference
# follows the object once bound.  A product set down elsewhere on purpose (CMB-117B, the
# turn-and-replace cycle) is announced: until it is found again, the one unclaimed proposal within
# the announced radius of where it stood, which no other instance's reference accounts for, is that
# product.

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import yaml

# The tray lies at world y below this; the shelf and the lanes are another duty's.
TRAY_MAX_Y_M = -0.40


@dataclass(frozen=True)
class ManifestObject:
    """One simulated object of the scenario manifest."""

    source_object_id: str
    sku: str
    product_class: str
    position: tuple[float, float, float]


def load_manifest(path: str | Path) -> list[ManifestObject]:
    """Load the tray objects of a scenario YAML (spawn_pose is world [x y z roll pitch yaw])."""
    document = yaml.safe_load(Path(path).read_text())
    objects = []
    for product in document.get("products", []):
        x, y, z = (float(v) for v in product["spawn_pose"][:3])
        if y > TRAY_MAX_Y_M:
            continue
        objects.append(
            ManifestObject(
                str(product["source_object_id"]),
                str(product.get("sku", "")),
                str(product.get("product_class", "")),
                (x, y, z),
            )
        )
    return objects


@dataclass
class _Instance:
    obj: ManifestObject
    reference: tuple[float, float]


class HandleAssigner:
    """Pose-gated handle assignment against a manifest."""

    def __init__(
        self,
        manifest: list[ManifestObject],
        association_radius_m: float = 0.035,
        ambiguity_margin_m: float = 0.020,
    ) -> None:
        if not (association_radius_m > 0.0 and ambiguity_margin_m > 0.0):
            raise ValueError("association radius and ambiguity margin must be positive")
        self.association_radius_m = association_radius_m
        self.ambiguity_margin_m = ambiguity_margin_m
        self._instances = [_Instance(o, (o.position[0], o.position[1])) for o in manifest]
        self.refusals: dict[str, int] = {"outside": 0, "ambiguous": 0, "contested": 0}
        # source_object_id -> search radius, for products announced as moving.
        self._moving: dict[str, float] = {}
        # source_object_id -> where it is announced to be (staged products), searched instead of
        # the place it stood.
        self._moving_at: dict[str, tuple[float, float]] = {}
        # Handles that left their place (a station look's finalize): they claim nothing until a
        # later announcement re-arms them, so they cannot shadow a product that takes their place.
        self._retired: set[str] = set()

    def expect_move(self, source_object_id: str, radius_m: float) -> bool:
        """Let the instance be found again within ``radius_m`` of its reference."""
        if not any(inst.obj.source_object_id == source_object_id for inst in self._instances):
            return False
        # A new announcement re-arms a retired handle: the caller is naming it again.
        self._retired.discard(source_object_id)
        self._moving[source_object_id] = float(radius_m)
        return True

    def expect_at(
        self, source_object_id: str, centre: tuple[float, float], radius_m: float
    ) -> bool:
        """
        Let the instance be found again within ``radius_m`` of ``centre``, wherever it stood.

        A product carried to a staging spot far from its column cannot be found by a radius around
        where it stood (that radius would contain its neighbours): the arm's own plan says where it
        is being set down, and only the candidate standing there is claimed.
        """
        if not self.expect_move(source_object_id, radius_m):
            return False
        self._moving_at[source_object_id] = (float(centre[0]), float(centre[1]))
        return True

    def settle_move(self, source_object_id: str, centre: tuple[float, float] | None) -> None:
        """End the search: the product is at ``centre`` (None: it did not move)."""
        self._moving.pop(source_object_id, None)
        self._moving_at.pop(source_object_id, None)
        if centre is None:
            return
        for inst in self._instances:
            if inst.obj.source_object_id == source_object_id:
                inst.reference = (float(centre[0]), float(centre[1]))

    def retire(self, source_object_id: str) -> bool:
        """
        Retire a handle: drop its placement state and let it claim no proposal until re-armed.

        A finalized station look's handle has left the pad. ``settle_move`` alone ends the search
        but leaves the handle's reference where the product stood, so the next product set down at
        the pad point is shadowed by a product that has gone (CMB-126 attempt 15: 004_01 was the
        only candidate for 004_04's look). Idempotent; ``expect_move``/``expect_at`` re-arm it.
        """
        self._moving.pop(source_object_id, None)
        self._moving_at.pop(source_object_id, None)
        known = any(inst.obj.source_object_id == source_object_id for inst in self._instances)
        if known:
            self._retired.add(source_object_id)
        return known

    def moving(self) -> dict[str, float]:
        return dict(self._moving)

    def retired(self) -> set[str]:
        return set(self._retired)

    def _claim_moved(self, centres, proposed: list[int | None]) -> None:
        """Give each announced product the unclaimed proposal nearest to where it stood."""
        for source_id, radius in list(self._moving.items()):
            if source_id in self._retired:
                continue
            index = next(
                (
                    i
                    for i, inst in enumerate(self._instances)
                    if inst.obj.source_object_id == source_id
                ),
                None,
            )
            if index is None or index in proposed:
                continue
            ref = self._moving_at.get(source_id, self._instances[index].reference)
            options = sorted(
                (math.hypot(cx - ref[0], cy - ref[1]), c)
                for c, (cx, cy) in enumerate(centres)
                if proposed[c] is None
                and math.hypot(cx - ref[0], cy - ref[1]) <= radius
                and all(
                    other is self._instances[index]
                    or other.obj.source_object_id in self._retired
                    or math.hypot(cx - other.reference[0], cy - other.reference[1])
                    > self.association_radius_m
                    for other in self._instances
                )
            )
            # Several candidates mean several unexplained objects: not a safe claim.
            if len(options) == 1:
                proposed[options[0][1]] = index
                del self._moving[source_id]
                self._moving_at.pop(source_id, None)

    def assign(self, centres: list[tuple[float, float]]) -> list[ManifestObject | None]:
        """Decide which instance each centre takes, against the references at the start."""
        proposed: list[int | None] = []
        for cx, cy in centres:
            distances = sorted(
                (math.hypot(cx - inst.reference[0], cy - inst.reference[1]), index)
                for index, inst in enumerate(self._instances)
                if inst.obj.source_object_id not in self._retired
            )
            if not distances or distances[0][0] > self.association_radius_m:
                self.refusals["outside"] += 1
                proposed.append(None)
                continue
            runner_up = distances[1][0] if len(distances) > 1 else math.inf
            if runner_up - distances[0][0] < self.ambiguity_margin_m:
                self.refusals["ambiguous"] += 1
                proposed.append(None)
                continue
            proposed.append(distances[0][1])
        if self._moving:
            self._claim_moved(centres, proposed)
        out: list[ManifestObject | None] = []
        for (cx, cy), index in zip(centres, proposed, strict=True):
            if index is None:
                out.append(None)
            elif proposed.count(index) > 1:
                self.refusals["contested"] += 1
                out.append(None)
            else:
                self._instances[index].reference = (cx, cy)
                out.append(self._instances[index].obj)
        return out


def describe(manifest: list[ManifestObject]) -> dict[str, Any]:
    """Summarize the manifest for logs."""
    return {"objects": len(manifest), "skus": sorted({o.sku for o in manifest})}
