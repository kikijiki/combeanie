# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""/identify_object answered from a script, for wiring tests that must not need torch (CMB-117)."""
# Not an identity channel: it reads the scenario manifest's SKU, which a camera cannot. It is so
# the default test suite can run the learned composition (tray duty, survey protocol, campaign) end
# to end without the sidecar environment, and says so in every reply (backend_name "scripted").
# Each object answers NOT_YET for its first ``pending_looks`` looks (with a turn guidance, so the
# survey takes its guided re-look), then IDENTIFIED with the registered product id that maps to the
# manifest SKU; a handle listed in ``left_to_human`` (comma separated) answers NEEDS_HUMAN
# instead; a SKU with no registered product answers UNKNOWN.

from __future__ import annotations

import sys

import rclpy
from rclpy.node import Node
from restocker_interfaces.srv import IdentifyObject

from restocker_perception.tray import mapping
from restocker_perception.tray.handles import load_manifest

IDENTIFIED, NOT_YET, NEEDS_HUMAN, UNKNOWN = 0, 1, 2, 3


def scripted_reply(
    look: int,
    sku: str | None,
    product_of_sku: dict[str, str],
    pending_looks: int,
    left_to_human: bool,
) -> dict:
    """Build the reply for the ``look``-th (0-based) look of an object."""
    base = {
        "sidecar_available": True,
        "has_sku": False,
        "sku": "",
        "has_gtin": False,
        "gtin": "",
        "rung": "",
        "reason": "",
        "look_index": min(look, 255),
        "has_turn": False,
        "suggested_turn_deg": float("nan"),
        "backend_name": "scripted",
    }
    if look < pending_looks:
        return {
            **base,
            "status": NOT_YET,
            "reason": "scripted: look again",
            "has_turn": True,
            "suggested_turn_deg": -40.0,
        }
    if left_to_human:
        return {**base, "status": NEEDS_HUMAN, "reason": "scripted: left to a human"}
    product = product_of_sku.get(sku or "")
    if product is None:
        return {**base, "status": UNKNOWN, "reason": "scripted: no registered product"}
    return {
        **base,
        "status": IDENTIFIED,
        "has_sku": True,
        "sku": product,
        "rung": "scripted",
        "reason": "scripted",
    }


class ScriptedIdentify(Node):
    def __init__(self) -> None:
        super().__init__("identify_object")
        for name, default in (
            ("object_manifest_path", ""),
            ("sku_map_path", ""),
            ("pending_looks", 1),
            ("left_to_human", ""),
        ):
            self.declare_parameter(name, default)
        get = lambda n: self.get_parameter(n).value  # noqa: E731
        self._sku_of = {
            o.source_object_id: o.sku for o in load_manifest(get("object_manifest_path"))
        }
        self._product_of_sku = {
            info.lane_sku: product
            for product, info in mapping.load_sku_map(get("sku_map_path")).items()
        }
        self._pending = int(get("pending_looks"))
        self._human = {h.strip() for h in str(get("left_to_human")).split(",") if h.strip()}
        self._looks: dict[str, int] = {}
        self.create_service(IdentifyObject, "identify_object", self._handle)
        self.get_logger().info("scripted identify_object ready (NOT an identity channel)")

    def _handle(self, request, response):
        key = request.object_key
        if request.reset:
            self._looks[key] = 0
        look = self._looks.get(key, 0)
        self._looks[key] = look + 1
        reply = scripted_reply(
            look, self._sku_of.get(key), self._product_of_sku, self._pending, key in self._human
        )
        for name, value in reply.items():
            if hasattr(response, name):
                setattr(response, name, value)
        return response


def main(argv=None) -> int:
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = ScriptedIdentify()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
