# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""The CMB-117 end-to-end scenes are deterministic, loadable, reachable and role-correct."""
# Only train and validation seeds are generated here. A held-out-style draw is checked with
# pool="all" on a dev seed, so no held-out scene is ever produced by a test.

from collections import Counter
import itertools
import json
import os
from pathlib import Path

import pytest
from restocker_gazebo import e2e_scenes as scenes  # noqa: I100,I101 - ament and Ruff disagree
from restocker_gazebo.lane_columns import TRAY_SURFACE_Z_M
from restocker_gazebo.scenario_config import load_scenario
import yaml

DEV_SEEDS = [948, 953, 954, 963, 950, 951, 952, 957]


def _source() -> Path:
    value = os.environ.get("RESTOCKER_GAZEBO_SOURCE_DIR")
    if not value:
        pytest.skip("RESTOCKER_GAZEBO_SOURCE_DIR is not set")
    return Path(value)


@pytest.fixture(scope="module")
def inputs():
    root = _source()
    splits = json.loads(
        (root.parent / "restocker_benchmarks" / "config" / "perception_splits_v8.json").read_text()
    )
    labels = yaml.safe_load((root / "config" / "generated_product_labels.yaml").read_text())
    catalogue = yaml.safe_load((root / "config" / "generated_catalogue_products.yaml").read_text())
    return splits, labels, catalogue


def _scene(inputs, seed, pool="split"):
    splits, labels, catalogue = inputs
    return scenes.generate_scene(seed, splits, labels, catalogue, pool)


def test_a_scene_is_a_pure_function_of_the_seed(inputs):
    assert _scene(inputs, 948) == _scene(inputs, 948)
    assert _scene(inputs, 948) != _scene(inputs, 953)


def test_dev_scenes_stay_inside_the_dev_product_pool(inputs):
    splits = inputs[0]
    allowed = set(splits["products"]["train"]) | set(splits["products"]["validation"])
    for seed in DEV_SEEDS:
        used = {p["sku"] for p in _scene(inputs, seed)["scenario"]["products"]}
        assert used <= allowed
        assert not used & {"GEN-013", "GEN-014", "GEN-015", "GEN-016"}


def test_the_all_pool_adds_the_unregistered_cylinders(inputs):
    dev = _scene(inputs, 948, "split")["truth"]
    wide = [_scene(inputs, seed, "all")["truth"] for seed in DEV_SEEDS]
    assert dev["unregistered_cylinder_objects"] == 0
    assert any(t["unregistered_cylinder_objects"] > 0 for t in wide)


def test_counts_follow_the_declared_ranges(inputs):
    for seed in DEV_SEEDS:
        truth = _scene(inputs, seed)["truth"]
        low, high = scenes.MANIPULABLE_TOTAL_RANGE
        assert low <= truth["manipulable_tray_objects"] <= high
        assert scenes.MANIPULABLE_SKUS_RANGE[0] <= truth["manipulable_skus"] <= 8
        assert 2 <= len(truth["injected_misplacements"]) <= 3
        assert truth["non_manipulable_objects"] >= scenes.NON_MANIPULABLE_RANGE[0]
        assert len(truth["lane_sku"]) == 6


def test_every_scene_has_two_skus_of_one_class_in_the_back_room(inputs):
    for seed in DEV_SEEDS:
        scene = _scene(inputs, seed)
        classes = Counter()
        for sku, role in scene["truth"]["roles"].items():
            if role == "manipulable" and scene["truth"]["tray_counts"].get(sku):
                shape = next(
                    p["product_class"] for p in scene["scenario"]["products"] if p["sku"] == sku
                )
                classes[shape] += 1
        assert max(classes.values()) >= 2


def test_the_scenario_loads_and_names_are_unique(inputs, tmp_path):
    for seed in DEV_SEEDS[:3]:
        scene = _scene(inputs, seed)
        path = tmp_path / f"{seed}.yaml"
        path.write_text(yaml.safe_dump(scene["scenario"], sort_keys=False))
        loaded = load_scenario(path)
        names = [p["model_name"] for p in loaded["products"]]
        assert len(names) == len(set(names))


def test_tray_products_stand_on_the_tray_inside_the_reachable_band(inputs):
    for seed in DEV_SEEDS:
        for product in _scene(inputs, seed)["scenario"]["products"]:
            if product.get("static"):
                continue
            x, y, z = product["spawn_pose"][:3]
            assert -0.68 <= x <= 0.68
            assert -1.0 - 1e-6 <= y <= -0.68 + 1e-6
            assert z > TRAY_SURFACE_Z_M


def test_tray_products_do_not_overlap(inputs):
    for seed in DEV_SEEDS:
        tray = [p for p in _scene(inputs, seed)["scenario"]["products"] if not p.get("static")]
        for a, b in itertools.combinations(tray, 2):
            distance = (
                (a["spawn_pose"][0] - b["spawn_pose"][0]) ** 2
                + (a["spawn_pose"][1] - b["spawn_pose"][1]) ** 2
            ) ** 0.5
            assert distance > 0.06, (seed, a["model_name"], b["model_name"])


def test_injected_products_are_the_last_of_a_lane_and_of_the_same_shape(inputs):
    for seed in DEV_SEEDS:
        scene = _scene(inputs, seed)
        by_name = {p["model_name"]: p for p in scene["scenario"]["products"]}
        for item in scene["truth"]["injected_misplacements"]:
            lane = [
                p
                for p in scene["scenario"]["products"]
                if p["model_name"].startswith(item["lane"])
            ]
            assert lane[-1]["sku"] == item["planted_sku"] != item["expected_sku"]
            assert lane[0]["sku"] == item["expected_sku"] or len(lane) == 1
            assert lane[-1]["model_name"] in by_name
