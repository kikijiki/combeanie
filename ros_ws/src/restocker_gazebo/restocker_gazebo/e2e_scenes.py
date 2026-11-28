# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Seeded showcase-like scenes for the CMB-117 end-to-end cutover round."""
# A scene is a pure function of (seed, product pool): the same inputs give the same YAML bytes.
# It stands the showcase shelf (six lanes, each with a declared class, SKU and target, stocked
# below target) and a back room whose columns hold registered manipulable SKUs (several SKUs of
# one class), unregistered cylinders, and products the arm cannot handle (boxes, contour bottles),
# and plants two or three wrong-SKU products, one at the rear of a lane each.
#
# POOLS. A train or validation seed draws only train and validation products of the split file;
# a held-out seed draws any product. Whether a product is registered is the split file's
# identity-round role, not the pool's, so a validation box that the round leaves unregistered is
# an unknown product in a dev scene. Contour bottles are outside the split product universe and
# are never registered. ``pool="all"`` draws a dev seed from every product; it exists only to
# count what a held-out-style draw yields and must never be simulated.
#
# TRAY. One SKU per column, columns on the approach-corridor pitch, the front product of a column
# nearest the arm. Unregistered cylinders and non-manipulable products stand in columns of their
# own, so no product ever blocks the feed of a stock the arm could take.

from __future__ import annotations

from collections import Counter
import math
from typing import Any

from restocker_gazebo.lane_columns import (  # noqa: I100,I101
    CATALOGUE,
    TRAY_SURFACE_Z_M,
    WORKCELL_POSE,
)
from restocker_gazebo.scenario_random import SplitMix64
from restocker_gazebo.showcase import (
    BASE_GEOMETRY,
    FAR_ROW_LIMIT_Y_M,
    FRONT_ROW_Y_M,
    ROW_GAP_M,
    TARGET_COUNT,
    column_pitch_m,
    lane_pose,
    row_count,
)

LANES = ("lane_01", "lane_02", "lane_03", "lane_04", "lane_05", "lane_06")
# Tray columns the 1.36 m usable width takes at the corridor pitch (about 0.13 m).
MAX_TRAY_COLUMNS = 10
MANIPULABLE_SKUS_RANGE = (5, 7)
MANIPULABLE_TOTAL_RANGE = (16, 20)
UNREGISTERED_CYLINDER_RANGE = (3, 5)
NON_MANIPULABLE_RANGE = (2, 4)
DEFICIT_RANGE = (2, 5)
MAX_LANES_PER_SKU = 2
MIN_DISTINCT_LANE_SKUS = 4
# Footprint radii of the products that are not catalogue cylinders (box: half the larger side).
NON_CYLINDER_RADIUS_M = {"contour_bottle": 0.045}
# Contoured bottles are perception-only (Card 110): the executor world has no collision geometry
# for them and the ground-truth adapter and the planning scene projector refuse the class, so a
# scene that stands one cannot be launched. The non-manipulable products of a launched scene are
# therefore boxes. The pool still reports them (role "contour") so counts say what was left out.
CONTOUR_BOTTLES_IN_EXECUTOR_WORLD = False


class SceneError(ValueError):
    """The inputs cannot produce a valid scene."""


def _spin(stream: SplitMix64, items: list[Any]) -> list[Any]:
    """Return a seeded Fisher-Yates shuffle of a copy of ``items``."""
    order = list(items)
    for index in range(len(order) - 1, 0, -1):
        other = stream.next_below(index + 1)
        order[index], order[other] = order[other], order[index]
    return order


def _between(stream: SplitMix64, low: int, high: int) -> int:
    """Draw a seeded integer in [low, high]."""
    return low + stream.next_below(high - low + 1)


def pools(
    splits: dict[str, Any], labels: dict[str, Any], seed: int, pool: str = "split"
) -> dict[str, list[str]]:
    """
    List the products a seed may draw, by role.

    ``manipulable``: registered upright cylinders; ``unregistered_cylinder``; ``box_registered``;
    ``box_unregistered``; ``contour``.
    """
    held_out = seed in splits["seeds"]["held_out"]
    if pool not in ("split", "all"):
        raise SceneError(f"unknown pool {pool}")
    if not held_out and seed not in splits["seeds"]["train"] + splits["seeds"]["validation"]:
        raise SceneError(f"seed {seed} is not in the split file")
    allowed = None
    if not held_out and pool == "split":
        allowed = set(splits["products"]["train"]) | set(splits["products"]["validation"])
    registered = set(splits["identity_round"]["registered_products"])
    rows = {row["sku"]: row for row in labels["products"]}
    out: dict[str, list[str]] = {
        "manipulable": [],
        "unregistered_cylinder": [],
        "box_registered": [],
        "box_unregistered": [],
        "contour": [],
    }
    for sku, row in sorted(rows.items()):
        shape = row["shape"]
        if shape == "contour_bottle":
            out["contour"].append(sku)
            continue
        if allowed is not None and sku not in allowed:
            continue
        if shape in BASE_GEOMETRY:
            key = "manipulable" if sku in registered else "unregistered_cylinder"
        elif shape == "box":
            key = "box_registered" if sku in registered else "box_unregistered"
        else:
            continue
        out[key].append(sku)
    return out


def _entry(row: dict[str, Any]) -> dict[str, Any]:
    return CATALOGUE[BASE_GEOMETRY[row["shape"]]]


def _radius_m(row: dict[str, Any]) -> float:
    if row["shape"] in BASE_GEOMETRY:
        return float(_entry(row)["radius_m"])
    if row["shape"] == "box":
        return float(max(row["size_xyz_m"][0], row["size_xyz_m"][1]) / 2.0)
    return NON_CYLINDER_RADIUS_M[row["shape"]]


def _height_m(row: dict[str, Any], template: dict[str, Any]) -> float:
    if row["shape"] in BASE_GEOMETRY:
        return float(_entry(row)["height_m"])
    return float(template["spawn_pose"][2] - TRAY_SURFACE_Z_M) * 2.0


def _draw_shelf(
    stream: SplitMix64, manipulable: list[str], rows: dict[str, dict[str, Any]]
) -> list[tuple[str, str, int, int]]:
    """(lane, sku, stocked, target) per lane."""
    for _ in range(64):
        picks = [manipulable[stream.next_below(len(manipulable))] for _ in LANES]
        counts = Counter(picks)
        if len(counts) >= MIN_DISTINCT_LANE_SKUS and max(counts.values()) <= MAX_LANES_PER_SKU:
            break
    else:
        raise SceneError("could not draw a shelf with the required SKU spread")
    shelf = []
    for lane, sku in zip(LANES, picks, strict=True):
        target = TARGET_COUNT[BASE_GEOMETRY[rows[sku]["shape"]]]
        deficit = _between(stream, *DEFICIT_RANGE)
        shelf.append((lane, sku, max(1, target - deficit), target))
    return shelf


def _tray_columns(
    stream: SplitMix64,
    shelf: list[tuple[str, str, int, int]],
    pool: dict[str, list[str]],
    rows: dict[str, dict[str, Any]],
) -> list[list[str]]:
    """List the SKU of each tray slot by column (front first), columns in a seeded order."""
    deficit: Counter[str] = Counter()
    for _, sku, stocked, target in shelf:
        deficit[sku] += target - stocked
    lane_skus = sorted(deficit)
    n_skus = _between(stream, *MANIPULABLE_SKUS_RANGE)
    n_skus = max(n_skus, len(lane_skus))
    extras = _spin(stream, [s for s in pool["manipulable"] if s not in deficit])
    skus = lane_skus + extras[: max(0, n_skus - len(lane_skus))]
    # At least two SKUs of one class in the back room.
    shapes = Counter(rows[s]["shape"] for s in skus)
    if max(shapes.values()) < 2:
        spare = [s for s in extras if s not in skus]
        if spare:
            skus.append(spare[0])
    capacity = {s: row_count(_entry(rows[s])["radius_m"]) for s in skus}
    counts = {}
    for sku in skus:
        want = (
            deficit.get(sku, 0) + _between(stream, 0, 2)
            if sku in deficit
            else _between(stream, 2, 4)
        )
        counts[sku] = max(1, min(capacity[sku], want))
    low, high = MANIPULABLE_TOTAL_RANGE
    goal = _between(stream, low, high)
    order = list(skus)
    for _ in range(200):
        total = sum(counts.values())
        if total == goal:
            break
        sku = order[stream.next_below(len(order))]
        if total < goal and counts[sku] < capacity[sku]:
            counts[sku] += 1
        elif total > goal and counts[sku] > 1:
            counts[sku] -= 1
    columns = [[sku] * counts[sku] for sku in skus]
    cylinders = pool["unregistered_cylinder"]
    if cylinders:
        sku = cylinders[stream.next_below(len(cylinders))]
        cap = row_count(_entry(rows[sku])["radius_m"])
        columns.append([sku] * min(cap, _between(stream, *UNREGISTERED_CYLINDER_RANGE)))
    non_manipulable = pool["box_registered"] + pool["box_unregistered"]
    if CONTOUR_BOTTLES_IN_EXECUTOR_WORLD:
        non_manipulable += pool["contour"]
    n_non = _between(stream, *NON_MANIPULABLE_RANGE)
    # All the products the arm cannot handle share one mixed column: nothing stands behind it.
    columns.append(
        [non_manipulable[stream.next_below(len(non_manipulable))] for _ in range(n_non)]
    )
    if len(columns) > MAX_TRAY_COLUMNS:
        raise SceneError("too many tray columns")
    return _spin(stream, columns)


def _non_manipulable_column(
    columns: list[list[str]], rows: dict[str, dict[str, Any]]
) -> int | None:
    """Find the index of the column holding the products the arm cannot handle, if any."""
    for index, column in enumerate(columns):
        if column and all(rows[sku]["shape"] not in BASE_GEOMETRY for sku in column):
            return index
    return None


def _tray_x(radii: list[float]) -> list[float]:
    steps = [column_pitch_m(a, b) for a, b in zip(radii, radii[1:], strict=False)]
    cursor = -sum(steps) / 2.0
    xs = [cursor]
    for step in steps:
        cursor += step
        xs.append(cursor)
    return [round(x, 6) for x in xs]


def _product(
    name: str, template: dict[str, Any], pose: list[float], *, static: bool
) -> dict[str, Any]:
    product = {
        key: template[key]
        for key in template
        if key not in ("model_name", "source_object_id", "spawn_pose", "static")
    }
    product = {
        "model_name": name,
        "source_object_id": f"sim:{name}",
        **product,
        "spawn_pose": pose,
    }
    if static:
        product["static"] = True
    return product


def _templates(catalogue: dict[str, Any]) -> dict[str, dict[str, Any]]:
    return {row["sku"]: row for row in catalogue["products"]}


def generate_scene(
    seed: int,
    splits: dict[str, Any],
    labels: dict[str, Any],
    catalogue: dict[str, Any],
    pool_mode: str = "split",
    *,
    with_boxes: bool = True,
) -> dict[str, Any]:
    """
    Return ``{"scenario", "lanes", "truth"}`` for one seed.

    ``with_boxes=False`` draws the same scene and leaves the boxes out (their column stays empty):
    the world state's snapshot decoder refuses a box object, so the ground-truth evidence path,
    which puts every simulator object on the ingest topic, cannot run a scene that has one. The
    paired control of the end-to-end round uses this variant; every other product is where the
    boxed scene puts it.
    """
    pool = pools(splits, labels, seed, pool_mode)
    rows = {row["sku"]: row for row in labels["products"]}
    templates = _templates(catalogue)
    if len(pool["manipulable"]) < MIN_DISTINCT_LANE_SKUS + 1:
        raise SceneError("the pool holds too few manipulable products")
    stream = SplitMix64(0xE2E5CE4E ^ (int(seed) * 0x9E3779B1))
    shelf = _draw_shelf(stream, pool["manipulable"], rows)
    products: list[dict[str, Any]] = []
    injected = []
    n_inject = 2 + stream.next_below(2)
    inject_lanes = set(_spin(stream, list(range(len(shelf))))[:n_inject])
    for index, (lane, sku, stocked, _target) in enumerate(shelf):
        row = rows[sku]
        base = BASE_GEOMETRY[row["shape"]]
        for slot in range(stocked):
            use = sku
            if index in inject_lanes and slot == stocked - 1:
                alternatives = [
                    s for s in pool["manipulable"] if s != sku and rows[s]["shape"] == row["shape"]
                ]
                if alternatives:
                    use = alternatives[stream.next_below(len(alternatives))]
                    injected.append({"lane": lane, "expected_sku": sku, "planted_sku": use})
            name = f"{lane}_{rows[use]['shape']}_{slot + 1:02d}"
            products.append(
                _product(name, templates[use], lane_pose(lane, base, slot), static=True)
            )
    columns = _tray_columns(stream, shelf, pool, rows)
    radii = [max(_radius_m(rows[sku]) for sku in column) for column in columns]
    xs = _tray_x(radii)
    skipped = None if with_boxes else _non_manipulable_column(columns, rows)
    tray_counts: Counter[str] = Counter()
    seen: Counter[str] = Counter()
    for column_index, (column, x_m) in enumerate(zip(columns, xs, strict=True)):
        if column_index == skipped:
            continue
        y_m = FRONT_ROW_Y_M
        previous = None
        for sku in column:
            radius = _radius_m(rows[sku])
            if previous is not None:
                y_m -= previous + radius + ROW_GAP_M
            previous = radius
            if FRONT_ROW_Y_M - y_m > FRONT_ROW_Y_M - FAR_ROW_LIMIT_Y_M + 1e-9:
                raise SceneError(f"a column of {sku} runs past the reachable tray")
            seen[sku] += 1
            name = f"stock_{sku.lower().replace('-', '_')}_{seen[sku]:02d}"
            height = _height_m(rows[sku], templates[sku])
            pose = [
                x_m,
                round(y_m, 6),
                round(TRAY_SURFACE_Z_M + height / 2.0, 6),
                0.0,
                0.0,
                round(stream.next_unit() * 2.0 * math.pi, 6),
            ]
            products.append(_product(name, templates[sku], pose, static=False))
            tray_counts[sku] += 1
    names = [p["model_name"] for p in products]
    if len(names) != len(set(names)):
        raise SceneError("model names must be unique")
    scenario = {
        "schema_version": 1,
        "pose_topic": "/world/restocking/pose/info",
        "frame_id": "world",
        "backend": {"name": "gazebo_ground_truth", "version": "harmonic_pose_v1"},
        "pose_covariance_diagonal": [1.0e-8] * 6,
        "workcell_pose": list(WORKCELL_POSE),
        "products": products,
    }
    lanes = {"schema_version": 1, "lanes": {}}
    deficits: Counter[str] = Counter()
    for lane, sku, stocked, target in shelf:
        lanes["lanes"][lane] = {
            "expected_product_class": _entry(rows[sku])["product_class"],
            "expected_sku": sku,
            "target_count": target,
        }
        deficits[sku] += target - stocked
    roles = {}
    for role, skus in pool.items():
        for sku in skus:
            roles[sku] = role
    manipulable_supply = {s: n for s, n in tray_counts.items() if roles.get(s) == "manipulable"}
    oracle_possible = sum(min(deficits[s], manipulable_supply.get(s, 0)) for s in deficits)
    truth = {
        "seed": seed,
        "pool": pool_mode,
        "variant": "with_boxes" if with_boxes else "no_boxes",
        "roles": {s: roles.get(s, "unknown") for s in sorted(rows)},
        "lane_sku": {lane: sku for lane, sku, _, _ in shelf},
        "lane_deficit": {lane: target - stocked for lane, _, stocked, target in shelf},
        "sku_deficit": dict(sorted(deficits.items())),
        "tray_counts": dict(sorted(tray_counts.items())),
        "manipulable_tray_objects": sum(manipulable_supply.values()),
        "manipulable_skus": len(manipulable_supply),
        "unregistered_cylinder_objects": sum(
            n for s, n in tray_counts.items() if roles.get(s) == "unregistered_cylinder"
        ),
        "non_manipulable_objects": sum(
            n
            for s, n in tray_counts.items()
            if roles.get(s) in ("box_registered", "box_unregistered", "contour")
        ),
        "unknown_tray_objects": sum(
            n
            for s, n in tray_counts.items()
            if roles.get(s) in ("unregistered_cylinder", "box_unregistered", "contour")
        ),
        "injected_misplacements": injected,
        "oracle_possible_transfers": oracle_possible,
        "total_lane_deficit": sum(deficits.values()),
    }
    return {"scenario": scenario, "lanes": lanes, "truth": truth}


def sample_counts(scenes: list[dict[str, Any]]) -> dict[str, Any]:
    """Total, over generated scenes, what the acceptance file's required_sample rows name."""

    def total(key: str) -> int:
        return sum(scene["truth"][key] for scene in scenes)

    return {
        "scenes": len(scenes),
        "manipulable_tray_objects": total("manipulable_tray_objects"),
        "manipulable_tray_objects_min_per_scene": min(
            s["truth"]["manipulable_tray_objects"] for s in scenes
        ),
        "manipulable_tray_objects_max_per_scene": max(
            s["truth"]["manipulable_tray_objects"] for s in scenes
        ),
        "unregistered_cylinder_objects": total("unregistered_cylinder_objects"),
        "non_manipulable_objects": total("non_manipulable_objects"),
        "unknown_tray_objects": total("unknown_tray_objects"),
        "injected_misplacements": sum(len(s["truth"]["injected_misplacements"]) for s in scenes),
        "lane_ends": len(scenes) * len(LANES),
        "oracle_possible_transfers": total("oracle_possible_transfers"),
        "total_lane_deficit": total("total_lane_deficit"),
        "sku_scene_pairs": sum(len(s["truth"]["sku_deficit"]) for s in scenes),
        "scenes_with_two_same_class_skus": sum(
            1
            for s in scenes
            if max(
                Counter(
                    sku_shape
                    for sku_shape in (
                        _shape_of(s, sku)
                        for sku in s["truth"]["tray_counts"]
                        if s["truth"]["roles"].get(sku) == "manipulable"
                    )
                ).values()
            )
            >= 2
        ),
    }


def _shape_of(scene: dict[str, Any], sku: str) -> str:
    for product in scene["scenario"]["products"]:
        if product["sku"] == sku:
            return product["product_class"]
    raise KeyError(sku)
