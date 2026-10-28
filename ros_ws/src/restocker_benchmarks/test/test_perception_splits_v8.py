# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Splits version 8 (CMB-117): the end-to-end cutover round's pre-declared, append-only seeds."""
# The seed lists below are those of the round's committed acceptance file
# (e2e_seeds_v8.json, sha256 499857445d765a68e5538d7997961de8aadc350e988f0825dc02eaa995912fa4). A
# mismatch voids the round, so this test is the guard: the v8 file must reproduce them exactly.

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from restocker_benchmarks import perception_splits as sp  # noqa: E402,I100,I101

CONFIG = Path(__file__).resolve().parent.parent / "config"
V7_EMBEDDED_SHA256 = "897ec163a269809c2836c75ca6a856897ca5e1cd440e34fecec76f527dc423ad"
DECLARED = {
    "train": [948, 953, 954, 963, 964, 967, 976, 979, 981, 982, 986, 987],
    "validation": [950, 951, 952, 957, 959, 973, 977, 978],
    "held_out": [
        947,
        949,
        955,
        956,
        958,
        960,
        961,
        962,
        965,
        966,
        968,
        969,
        970,
        971,
        972,
        974,
        975,
        980,
        983,
        984,
        985,
        988,
        989,
        990,
    ],
}


@pytest.fixture(scope="module")
def v7():
    return sp.load_splits(CONFIG / "perception_splits_v7.json")


@pytest.fixture(scope="module")
def v8():
    return sp.load_splits(CONFIG / "perception_splits_v8.json")


def test_version_seven_is_untouched(v7):
    assert v7["sha256"] == V7_EMBEDDED_SHA256


def test_version_eight_reproduces_and_keeps_every_assignment(v7, v8):
    assert v8["schema_version"] == 8 and v8["extension"]["base_sha256"] == V7_EMBEDDED_SHA256
    assert sp.reproduce_extension(v8) == v8
    assert sp.validate_splits(v8) == []
    for kind in ("products", "seeds"):
        for name in sp.SPLIT_NAMES:
            assert set(v7[kind][name]) <= set(v8[kind][name])
    assert v8["products"] == v7["products"]
    assert (
        v8["identity_round"]["registered_products"] == v7["identity_round"]["registered_products"]
    )


def test_the_added_seeds_are_the_declared_ones(v8):
    added = {name: [s for s in v8["seeds"][name] if s >= 947] for name in sp.SPLIT_NAMES}
    assert added == DECLARED
    assert v8["extension"]["added_seed_range"] == [947, 990]


def test_every_version_seven_held_out_seed_is_burned(v7, v8):
    assert v8["identity_round"]["burned_through_seed"] == 946
    assert set(v7["seeds"]["held_out"]) <= set(v8["held_out_generations"]["burned"])
    assert set(v8["held_out_generations"]["fresh"]) == set(DECLARED["held_out"])
    assert sp.held_out_generation(v8, max(v7["seeds"]["held_out"])) == "burned"
    assert sp.held_out_generation(v8, 947) == "fresh"


def test_a_version_five_base_is_refused():
    v5 = sp.load_splits(CONFIG / "perception_splits_v5.json")
    with pytest.raises(ValueError):
        sp.extend_e2e_seeds(v5, last_seed=990, seed_counts=(12, 8, 24), burn_held_out_through=946)
