#!/usr/bin/env python3
# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""CMB-117 end-to-end recorder: watch one campaign run and write what happened as one JSON.

Run it inside the same ROS domain as the stack under test (run_arm.bash does). It reads the
campaign status, every ground-truth object observation (both the demoted topic and, when ground
truth is pinned onto the ingest topic, that one -- told apart by backend_name) and every other
observation the world state would ingest. It publishes nothing and calls nothing.

The record keeps the raw facts a scorer needs and no verdict: for every object the simulator
reports, its declared class and SKU, where it first and last stood (tray or lane N), and the first
identity the ingest topic ever gave it (the world state's SKU is write-once, so the first one is
the one that counts).
"""

import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from restocker_interfaces.msg import (
    AutonomousRestockCampaignStatus,
    Inventory,
    LaneStock,
    ObjectObservation,
)

GT_BACKEND = "gazebo_ground_truth"
INGEST = "/perception/object_observations"
GT_DEMOTED = "/perception/ground_truth/object_observations"
STATUS = "/autonomous_restock_campaign/status"
LANE_CENTRES_X = {
    "lane_01": -1.0,
    "lane_02": -0.6,
    "lane_03": -0.2,
    "lane_04": 0.2,
    "lane_05": 0.6,
    "lane_06": 1.0,
}
LANE_HALF_WIDTH_M = 0.2
SHELF_MIN_Y_M = 0.6
TRAY_MAX_Y_M = 0.0
TERMINAL = {
    AutonomousRestockCampaignStatus.PHASE_FRONT_FULL: "FRONT_FULL",
    AutonomousRestockCampaignStatus.PHASE_STOCK_EXHAUSTED: "STOCK_EXHAUSTED",
    AutonomousRestockCampaignStatus.PHASE_BLOCKED: "BLOCKED",
    AutonomousRestockCampaignStatus.PHASE_COMPLETE: "COMPLETE",
}
CLASS_NAMES = {0: "unknown", 1: "can", 2: "small_bottle", 3: "large_bottle", 4: "box"}


def zone_of(x: float, y: float) -> str:
    """Tray, lane_NN, or other, from a world position."""
    if y >= SHELF_MIN_Y_M:
        lane = min(LANE_CENTRES_X, key=lambda name: abs(LANE_CENTRES_X[name] - x))
        if abs(LANE_CENTRES_X[lane] - x) <= LANE_HALF_WIDTH_M:
            return lane
        return "shelf_other"
    if y <= TRAY_MAX_Y_M:
        return "tray"
    return "other"


class Recorder(Node):
    def __init__(self) -> None:
        super().__init__("cmb117_e2e_recorder")
        self.statuses: list[dict] = []
        self.objects: dict[str, dict] = {}
        self.first_wall = None
        reliable = QoSProfile(depth=64, reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            AutonomousRestockCampaignStatus, STATUS, self._on_status, status_qos
        )
        for topic in (INGEST, GT_DEMOTED):
            self.create_subscription(ObjectObservation, topic, self._on_object, reliable)
        self.lane_stock: list[dict] = []
        self.inventories: list[dict] = []
        self.create_subscription(LaneStock, "/perception/lane_stock", self._on_stock, reliable)
        self.create_subscription(Inventory, "/perception/inventory", self._on_inventory, reliable)

    def _on_status(self, message: AutonomousRestockCampaignStatus) -> None:
        if self.first_wall is None:
            self.first_wall = time.monotonic()
        self.statuses.append(
            {
                "wall": time.monotonic(),
                "sequence": message.sequence,
                "phase": message.phase,
                "successful_transfers": message.successful_transfers,
                "total_front_deficit": message.total_front_deficit,
                "total_back_stock": message.total_back_stock,
                "survey_arm_time_sec": message.survey_arm_time_sec,
                "transfer_arm_time_sec": message.transfer_arm_time_sec,
                "needs_human_count": message.needs_human_count,
                "sku_not_wanted_views": message.sku_not_wanted_views,
                "identity_pending_views": message.identity_pending_views,
                "identity_close_views": message.identity_close_views,
                "detail": message.detail,
            }
        )

    def _on_stock(self, message: LaneStock) -> None:
        self.lane_stock.append(
            {
                "wall": time.monotonic(),
                "lane_id": message.lane_id,
                "state": int(message.state),
                "reason": int(message.reason),
                "count_estimate": int(message.count_estimate),
                "count_min": int(message.count_min),
                "count_max": int(message.count_max),
                "count_consistent": bool(message.count_consistent),
                "composition": int(message.composition),
                "misplaced": bool(message.misplaced),
                "misplaced_named_count": int(message.misplaced_named_count),
                "expected_sku": message.expected_sku,
            }
        )

    def _on_inventory(self, message: Inventory) -> None:
        self.inventories.append(
            {
                "wall": time.monotonic(),
                "lanes_total": int(message.lanes_total),
                "lanes_fresh": int(message.lanes_fresh),
                "lanes_unread": int(message.lanes_unread),
                "discrepancy_count": int(message.discrepancy_count),
                "tray_count": int(message.tray_count),
                "skus": [
                    {
                        "sku": sku.sku,
                        "total_min": int(sku.total_min),
                        "total_max": int(sku.total_max),
                        "total_estimate": int(sku.total_estimate),
                        "complete": bool(sku.complete),
                        "tray_count": int(sku.tray_count),
                    }
                    for sku in message.skus
                ],
            }
        )
        self.inventories = self.inventories[-3:] + self.inventories[:1] if len(self.inventories) > 4 else self.inventories

    def _on_object(self, message: ObjectObservation) -> None:
        if not message.source_object_id or message.status != ObjectObservation.STATUS_OK:
            return
        position = message.pose.pose.position
        entry = self.objects.setdefault(
            message.source_object_id,
            {
                "truth_class": None,
                "truth_sku": None,
                "first_xy": None,
                "last_xy": None,
                "admitted_count": 0,
                "admitted_first": None,
                "admitted_states": {},
                "admitted_backends": [],
            },
        )
        if message.backend_name == GT_BACKEND:
            entry["truth_class"] = CLASS_NAMES.get(message.product_class, "unknown")
            entry["truth_sku"] = message.sku if message.has_sku else None
            xy = [position.x, position.y]
            entry["first_xy"] = entry["first_xy"] or xy
            entry["last_xy"] = xy
            return
        entry["admitted_count"] += 1
        if message.backend_name not in entry["admitted_backends"]:
            entry["admitted_backends"].append(message.backend_name)
        state = int(message.identity_state)
        entry["admitted_states"][str(state)] = entry["admitted_states"].get(str(state), 0) + 1
        if entry["admitted_first"] is None and (message.has_sku or state):
            entry["admitted_first"] = {
                "has_sku": bool(message.has_sku),
                "sku": message.sku if message.has_sku else None,
                "identity_state": state,
                "class": CLASS_NAMES.get(message.product_class, "unknown"),
            }

    def done(self) -> str | None:
        for status in reversed(self.statuses):
            if status["phase"] in TERMINAL:
                return TERMINAL[status["phase"]]
        return None

    def document(self, args, outcome: str, timed_out: bool, started: float) -> dict:
        objects = {}
        for name, entry in sorted(self.objects.items()):
            if entry["first_xy"] is None:
                continue
            objects[name] = {
                **entry,
                "initial_zone": zone_of(*entry["first_xy"]),
                "final_zone": zone_of(*entry["last_xy"]),
            }
        last = self.statuses[-1] if self.statuses else {}
        return {
            "schema": "cmb117-e2e-run-1",
            "arm": args.arm,
            "scene": args.scene,
            "seed": args.seed,
            "outcome": outcome,
            "timed_out": timed_out,
            "wall_sec": time.monotonic() - started,
            "status_count": len(self.statuses),
            "final_status": last,
            "phases_seen": sorted({s["phase"] for s in self.statuses}),
            "objects": objects,
            "lane_stock": self.lane_stock,
            "inventories": self.inventories,
        }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--arm", required=True)
    parser.add_argument("--scene", required=True)
    parser.add_argument("--seed", default="fixed")
    parser.add_argument("--out", required=True)
    parser.add_argument("--timeout-sec", type=float, default=1800.0)
    parser.add_argument("--settle-sec", type=float, default=15.0)
    args = parser.parse_args()
    rclpy.init()
    node = Recorder()
    started = time.monotonic()
    terminal_at = None
    timed_out = False
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        if node.done() and terminal_at is None:
            terminal_at = now
        # A few more seconds after the terminal phase so the last product's pose is the settled one.
        if terminal_at is not None and now - terminal_at >= args.settle_sec:
            break
        if now - started > args.timeout_sec:
            timed_out = True
            break
    outcome = node.done() or ("TIMEOUT" if timed_out else "ABORTED")
    document = node.document(args, outcome, timed_out, started)
    Path(args.out).write_text(json.dumps(document, indent=1, sort_keys=True) + "\n")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if math.isfinite(document["wall_sec"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
