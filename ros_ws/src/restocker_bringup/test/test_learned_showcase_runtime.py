# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""
CMB-117: the showcase on the learned sensor path, with a scripted identity service.

This is a wiring test, not an identification measurement. `identity_source:=learned` runs the
depth-proposal tray duty, the tray survey's announce / wait / re-look protocol and the campaign's
wanted-SKU selection on the showcase scene, with `identity_backend:=scripted`: an /identify_object
that answers from the scenario manifest (NOT_YET with a turn guidance on the first look, then the
registered product). It needs no torch. What it asserts:

- the campaign reaches PHASE_COMPLETE after two progress cycles of real transfers, without a
  terminal failure phase;
- the survey really re-looked (identity_pending_views) and every transfer had a close view;
- every observation admitted on the ingest topic that carries a SKU names the product ground
  truth has at that place (the identity receipt), none comes from the ground-truth backend, and
  no object ever carries a SKU with IDENTITY_UNKNOWN_PRODUCT.

Identification quality on the real ladder is the held-out end-to-end round's business.
"""

import math
from pathlib import Path
import tempfile
import time
import unittest

import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from restocker_interfaces.msg import AutonomousRestockCampaignStatus, ObjectObservation
import yaml

CYCLES = 2
INGEST = "/perception/object_observations"
GROUND_TRUTH = "/perception/ground_truth/object_observations"
GT_BACKEND = "gazebo_ground_truth"


def _sku_map_file() -> str:
    """{GTIN: lane SKU} for the generated catalogue's cylinders, in a file the launch reads."""
    from ament_index_python.packages import get_package_share_directory  # noqa: PLC0415

    labels = yaml.safe_load(
        (
            Path(get_package_share_directory("restocker_gazebo"))
            / "config"
            / "generated_product_labels.yaml"
        ).read_text()
    )
    products = {
        row["gtin"]: {"sku": row["sku"], "shape": "cylinder"}
        for row in labels["products"]
        if row["shape"] in ("can", "small_bottle", "large_bottle") and row.get("gtin")
    }
    path = Path(tempfile.mkdtemp(prefix="cmb117_sku_map_")) / "sku_map.yaml"
    path.write_text(yaml.safe_dump({"products": products}))
    return str(path)


@pytest.mark.launch_test
def generate_test_description():
    """The showcase on `identity_source:=learned`, identity answered by the scripted backend."""
    baseline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("restocker_bringup"), "launch", "baseline.launch.py"]
            )
        ),
        launch_arguments={
            "identity_source": "learned",
            "identity_backend": "scripted",
            "sku_map_path": _sku_map_file(),
            "gui": "false",
            "rviz": "false",
            "planning_smoke": "false",
            "motion_enabled": "true",
            "controller_timeout": "30.0",
            "scenario_config": PathJoinSubstitution(
                [FindPackageShare("restocker_gazebo"), "config", "showcase_products.yaml"]
            ),
            "world": PathJoinSubstitution(
                [FindPackageShare("restocker_gazebo"), "worlds", "restocking_showcase.sdf"]
            ),
            "bundle_scenario": "true",
            "scene_materials": PathJoinSubstitution(
                [FindPackageShare("restocker_gazebo"), "config", "showcase_materials.yaml"]
            ),
            "lane_semantics": PathJoinSubstitution(
                [FindPackageShare("restocker_world_state"), "config", "showcase_lanes.yaml"]
            ),
            "lane_policy_state": "",
            "task_execution_timeout_ms": "180000",
            "autonomous_campaign": "true",
            "campaign_restart_acknowledged": "true",
            "campaign_max_cycles": str(CYCLES),
            "campaign_cycle_period": "0.0",
        }.items(),
    )
    return launch.LaunchDescription([baseline, launch_testing.actions.ReadyToTest()])


generate_test_description.__ready_to_test_action_timeout__ = 90.0


class TestLearnedShowcaseRuntime(unittest.TestCase):
    """The learned composition moves stock, and every name it admits is the true one."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("learned_showcase_runtime_test")
        cls.statuses = []
        cls.truth = {}
        cls.admitted = []
        status_qos = QoSProfile(
            depth=64,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        reliable = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        cls.subscriptions = [
            cls.node.create_subscription(
                AutonomousRestockCampaignStatus,
                "/autonomous_restock_campaign/status",
                cls.statuses.append,
                status_qos,
            ),
            cls.node.create_subscription(ObjectObservation, GROUND_TRUTH, cls._on_truth, reliable),
            cls.node.create_subscription(ObjectObservation, INGEST, cls._on_ingest, reliable),
        ]

    @classmethod
    def _on_truth(cls, message):
        if message.has_sku and message.source_object_id:
            cls.truth[message.source_object_id] = message.sku

    @classmethod
    def _on_ingest(cls, message):
        cls.admitted.append(message)

    @classmethod
    def tearDownClass(cls):
        for subscription in cls.subscriptions:
            cls.node.destroy_subscription(subscription)
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait_for_complete(self, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            done = [
                s
                for s in self.statuses
                if s.phase == AutonomousRestockCampaignStatus.PHASE_COMPLETE
            ]
            if done:
                return done[-1]
            failed = [
                s
                for s in self.statuses
                if s.phase
                in (
                    AutonomousRestockCampaignStatus.PHASE_BLOCKED,
                    AutonomousRestockCampaignStatus.PHASE_STOCK_EXHAUSTED,
                )
            ]
            if failed:
                self.fail(f"campaign ended before completing its cycles: {failed[-1].detail}")
        self.fail("timed out waiting for the campaign to complete its cycles")

    def test_two_cycles_move_stock_on_the_learned_path_and_every_admitted_name_is_true(self):
        complete = self._wait_for_complete(3600.0)
        self.assertEqual(complete.successful_transfers, CYCLES)
        self.assertGreaterEqual(complete.identity_close_views, complete.successful_transfers)
        self.assertGreaterEqual(
            complete.identity_pending_views,
            1,
            "the scripted service answers NOT_YET first: the survey must have looked again",
        )
        self.assertEqual(complete.needs_human_count, 0)
        self.assertTrue(self.admitted, "nothing was admitted on the ingest topic")
        named = 0
        for message in self.admitted:
            self.assertNotEqual(message.backend_name, GT_BACKEND)
            self.assertTrue(math.isfinite(message.pose.pose.position.x))
            if message.identity_state == ObjectObservation.IDENTITY_UNKNOWN_PRODUCT:
                self.assertFalse(message.has_sku, "an unknown product never carries a SKU")
            if message.has_sku and message.identity_state == ObjectObservation.IDENTITY_IDENTIFIED:
                named += 1
                truth = self.truth.get(message.source_object_id)
                if truth is not None:
                    self.assertEqual(message.sku, truth, message.source_object_id)
        self.assertGreaterEqual(named, CYCLES)
