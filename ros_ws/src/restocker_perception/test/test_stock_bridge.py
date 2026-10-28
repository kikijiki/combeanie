# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""The stock bridge acts only on a named misplacement, only once per lane, and only invalidates."""

import pytest

rclpy = pytest.importorskip("rclpy")
from restocker_interfaces.msg import LaneStock  # noqa: E402
from restocker_perception.stock import bridge  # noqa: E402


def _stock(**fields):
    message = LaneStock()
    message.lane_id = "lane_01"
    message.state = LaneStock.STATE_ESTIMATED
    for name, value in fields.items():
        setattr(message, name, value)
    return message


def test_only_a_named_misplacement_contradicts_the_ledger():
    assert bridge.contradicts_ledger(
        _stock(
            misplaced=True, composition=LaneStock.COMPOSITION_MISPLACED, misplaced_named_count=1
        )
    )
    assert not bridge.contradicts_ledger(_stock(composition=LaneStock.COMPOSITION_CONFORMING))
    assert not bridge.contradicts_ledger(_stock(composition=LaneStock.COMPOSITION_UNKNOWN))
    assert not bridge.contradicts_ledger(
        _stock(
            misplaced=True, composition=LaneStock.COMPOSITION_MISPLACED, misplaced_named_count=0
        )
    )
    assert not bridge.contradicts_ledger(
        _stock(
            state=LaneStock.STATE_CANNOT_TELL,
            misplaced=True,
            composition=LaneStock.COMPOSITION_MISPLACED,
            misplaced_named_count=1,
        )
    )
