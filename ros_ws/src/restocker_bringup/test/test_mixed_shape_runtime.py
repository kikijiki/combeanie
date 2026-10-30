# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Headless smoke for the CMB-123 scenes: a contour bottle transferred to its lane, boxes left alone.

RESTOCKER_MIXED_SCENE selects ``contour`` (showcase_contour_*) or ``boxes`` (showcase_boxes_*).
Both run on the ground-truth evidence path with one campaign cycle.
"""

import math
import os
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

SCENE = os.environ.get("RESTOCKER_MIXED_SCENE", "contour")
CYCLES = 1
BOX_MOVE_LIMIT_M = 0.01


@pytest.mark.launch_test
def generate_test_description():
    """Run the public baseline composition with the demo's scenario and campaign switches."""
    baseline = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("restocker_bringup"), "launch", "baseline.launch.py"]
            )
        ),
        launch_arguments={
            # Ground-truth path pins (Milestone 10 Stage 7 default switch):
            "object_observation_topic": "/perception/object_observations",
            "tray_overview_perception": "false",
            "tray_confirm_perception": "false",
            "gui": "false",
            "rviz": "false",
            "planning_smoke": "false",
            "motion_enabled": "true",
            "controller_timeout": "30.0",
            "scenario_config": PathJoinSubstitution(
                [FindPackageShare("restocker_gazebo"), "config", f"showcase_{SCENE}_products.yaml"]
            ),
            "world": PathJoinSubstitution(
                [FindPackageShare("restocker_gazebo"), "worlds", "restocking_showcase.sdf"]
            ),
            "bundle_scenario": "true",
            "scene_materials": PathJoinSubstitution(
                [FindPackageShare("restocker_gazebo"), "config", "showcase_materials.yaml"]
            ),
            "lane_observation_topic": "/perception/ground_truth/lane_observations",
            "product_observation_max_age": "2.0",
            "selection_object_max_age_ms": "2000",
            "task_execution_timeout_ms": "180000",
            "placement_require_column_growth": "false",
            "autonomous_campaign": "true",
            # Card 086: a fresh simulated world is settled; acknowledge the restart gate.
            "campaign_restart_acknowledged": "true",
            # One cycle, at most one transfer: PHASE_COMPLETE at the bound.
            "campaign_max_cycles": str(CYCLES),
            "campaign_cycle_period": "0.0",
            # The mode loop idles at a zero section 4 deficit (target_count minus held at the
            # catalogued pitch). showcase_lanes.yaml declares can 10, small bottle 9 and large
            # bottle 6 per lane, short of surveyed capacity where the adaptive release inserts
            # into the column and the rear-gap growth under-counts against the pitch. Persistence
            # is disabled so a stale SetLanePolicy document cannot overlay these targets.
            "lane_semantics": PathJoinSubstitution(
                [
                    FindPackageShare("restocker_world_state"),
                    "config",
                    f"showcase_{SCENE}_lanes.yaml",
                ]
            ),
            "lane_policy_state": "",
        }.items(),
    )
    return launch.LaunchDescription([baseline, launch_testing.actions.ReadyToTest()])


class TestMixedShapeRuntime(unittest.TestCase):
    """The stack admits contour bottles and boxes; boxes are never grasped."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("mixed_shape_runtime_test")
        cls.statuses = []
        cls.box_poses = {}
        cls.first_box_poses = {}
        qos = QoSProfile(
            depth=64,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.status_sub = cls.node.create_subscription(
            AutonomousRestockCampaignStatus,
            "/autonomous_restock_campaign/status",
            cls.statuses.append,
            qos,
        )
        cls.object_sub = cls.node.create_subscription(
            ObjectObservation, "/perception/object_observations", cls._on_object, 200
        )

    @classmethod
    def _on_object(cls, message):
        if message.product_class != ObjectObservation.PRODUCT_CLASS_BOX:
            return
        position = message.pose.pose.position
        point = (position.x, position.y, position.z)
        cls.first_box_poses.setdefault(message.source_object_id, point)
        cls.box_poses[message.source_object_id] = point

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait_for_phase(self, phase, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            matching = [status for status in self.statuses if status.phase == phase]
            if matching:
                return matching[-1]
            blocked = [
                status
                for status in self.statuses
                if status.phase
                in (
                    AutonomousRestockCampaignStatus.PHASE_BLOCKED,
                    AutonomousRestockCampaignStatus.PHASE_STOCK_EXHAUSTED,
                )
            ]
            if blocked:
                self.fail(f"campaign terminated early: {blocked[-1].detail}")
        phases = [(status.sequence, status.phase, status.detail) for status in self.statuses]
        self.fail(f"timed out waiting for campaign phase {phase}; observed {phases}")

    def test_scene_is_measured_and_one_transfer_completes_without_touching_a_box(self):
        measured = self._wait_for_phase(AutonomousRestockCampaignStatus.PHASE_MEASURED, 900.0)
        self.assertTrue(measured.front_survey_complete)
        self.assertTrue(measured.back_survey_complete)
        deficits = dict(zip(measured.product_classes, measured.front_deficits, strict=True))
        if SCENE == "contour":
            contour = AutonomousRestockCampaignStatus.PRODUCT_CLASS_CONTOUR_BOTTLE
            self.assertEqual(deficits[contour], 3)
        else:
            self.assertEqual(sum(deficits.values()), 1)
        complete = self._wait_for_phase(AutonomousRestockCampaignStatus.PHASE_COMPLETE, 2400.0)
        self.assertEqual(complete.successful_transfers, CYCLES)
        if SCENE == "boxes":
            self.assertTrue(self.first_box_poses, "no box was ever observed")
            for name, start in self.first_box_poses.items():
                self.assertLess(
                    math.dist(start, self.box_poses[name]), BOX_MOVE_LIMIT_M, f"{name} moved"
                )
