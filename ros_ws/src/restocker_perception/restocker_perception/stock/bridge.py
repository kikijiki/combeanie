# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""stock_bridge: lets a lane stock contradiction invalidate lane evidence, and nothing else."""
# CMB-ADR-0023 stage B. ``ShelfLane.contents`` stays the ledger (CMB-ADR-0012) and the lane stock
# estimate is evidence, never authority (CMB-ADR-0004): this node can only ask the world state to
# mark a lane's evidence invalid (``InvalidateLaneEvidence``, the service CMB-ADR-0019 gave the
# negative observations), which makes the campaign re-survey that lane. It never writes contents,
# counts or SKUs. The one contradiction it acts on is the one the policy-level estimate can raise
# by itself: the estimator named products in the lane that are not the lane's SKU
# (``composition == MISPLACED``), which needs an identity channel on the lane faces. A lane is
# invalidated at most ``max_per_lane`` times per run, so a contradiction that survives its re-survey
# cannot loop the campaign.

from __future__ import annotations

from collections import Counter
import sys
import threading

import rclpy
from rclpy.node import Node
from restocker_interfaces.msg import LaneStock
from restocker_interfaces.srv import GetWorldState, InvalidateLaneEvidence

COMPOSITION_MISPLACED = LaneStock.COMPOSITION_MISPLACED


def contradicts_ledger(stock) -> bool:
    """Whether a LaneStock reading contradicts the lane policy by what it named in the lane."""
    return (
        stock.state == LaneStock.STATE_ESTIMATED
        and bool(stock.misplaced)
        and stock.composition == COMPOSITION_MISPLACED
        and stock.misplaced_named_count >= 1
    )


class StockBridge(Node):
    """Subscribes to LaneStock; invalidates a contradicted lane's evidence, once."""

    def __init__(self, **node_options) -> None:
        super().__init__("stock_bridge", **node_options)
        for name, default in (
            ("lane_stock_topic", "/perception/lane_stock"),
            ("world_state_service", "/world_state/get_snapshot"),
            ("invalidate_service", "/world_state/invalidate_lane_evidence"),
            ("max_per_lane", 1),
        ):
            self.declare_parameter(name, default)
        self._max = int(self.get_parameter("max_per_lane").value)
        self._done: Counter[str] = Counter()
        self._lock = threading.Lock()
        self._world = self.create_client(
            GetWorldState, self.get_parameter("world_state_service").value
        )
        self._invalidate = self.create_client(
            InvalidateLaneEvidence, self.get_parameter("invalidate_service").value
        )
        self.create_subscription(
            LaneStock, self.get_parameter("lane_stock_topic").value, self._on_stock, 10
        )
        self.get_logger().info("stock_bridge ready: lane stock may only invalidate lane evidence")

    def _on_stock(self, stock: LaneStock) -> None:
        if not contradicts_ledger(stock):
            return
        with self._lock:
            if self._done[stock.lane_id] >= self._max:
                return
            self._done[stock.lane_id] += 1
        request = GetWorldState.Request()
        future = self._world.call_async(request)
        future.add_done_callback(lambda f, lane=stock.lane_id: self._with_snapshot(lane, f))

    def _with_snapshot(self, lane_id: str, future) -> None:
        try:
            snapshot = future.result().snapshot
        except Exception as error:  # noqa: BLE001 - a lost answer leaves the lane as it was
            self.get_logger().warning(f"no world state for {lane_id}: {error!r}")
            return
        lane = next((entry for entry in snapshot.lanes if entry.id == lane_id), None)
        if lane is None or lane.evidence_revision == 0:
            return
        request = InvalidateLaneEvidence.Request()
        request.lane_id = lane_id
        request.expected_lane_revision = lane.evidence_revision
        self._invalidate.call_async(request)
        self.get_logger().info(
            f"lane stock named a product that is not {lane.expected_sku}: "
            f"evidence of {lane_id} invalidated at revision {lane.evidence_revision}"
        )


def main(argv=None) -> int:
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = StockBridge()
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
