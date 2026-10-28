# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""The scripted identity service answers the protocol the survey depends on."""

import pytest

pytest.importorskip("rclpy")

from restocker_perception.identity.scripted_service import (  # noqa: E402
    IDENTIFIED,
    NEEDS_HUMAN,
    NOT_YET,
    UNKNOWN,
    scripted_reply,
)

PRODUCTS = {"GEN-001": "2000000000015"}


def test_pending_then_identified_with_a_turn_guidance_first():
    first = scripted_reply(0, "GEN-001", PRODUCTS, 1, False)
    assert first["status"] == NOT_YET and first["has_turn"] and not first["has_sku"]
    second = scripted_reply(1, "GEN-001", PRODUCTS, 1, False)
    assert second["status"] == IDENTIFIED and second["sku"] == "2000000000015"


def test_a_listed_handle_is_left_to_a_human_and_an_unregistered_sku_is_unknown():
    assert scripted_reply(1, "GEN-001", PRODUCTS, 1, True)["status"] == NEEDS_HUMAN
    assert scripted_reply(1, "GEN-008", PRODUCTS, 1, False)["status"] == UNKNOWN
