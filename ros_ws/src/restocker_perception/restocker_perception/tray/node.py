# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""learned_tray_perception: the two tray duties on depth proposals and identity-ladder verdicts."""
# One node serves what the C++ ``perception_node`` serves twice. OVERVIEW publishes candidates on
# ``/perception/tray_candidates`` (the world state never ingests it); CONFIRM publishes on
# ``/perception/object_observations`` (the topic it admits), and only from a settled close view.
# Both come from the same geometry proposals (depth alone: the colour gate of the legacy backend
# cannot see a label-textured product), named by the manifest handle assigner.
#
# IDENTITY. The tray survey announces the candidate it is about to confirm on
# ``target_topic``. At the first settled close frame the node cuts that proposal's crop, asks
# ``/identify_object`` (key = the handle) and publishes the mapped verdict (mapping.py). Until the
# verdict arrives it publishes NOTHING for the target, so the survey can only ever see the verdict.
# Every other proposal in view is published pose-only (``IDENTITY_NOT_ASSESSED``, no SKU) so the
# world state tracks it as an obstacle; an object whose identity is final (identified, left to a
# human, unknown) carries it on every later frame, overview candidates included.
#
# STATION (CMB-126). The inspection station cycle announces one look at a time on
# ``station_target_topic``: the handle it just set down and the pad point (tray/station.py). While
# a station target is pending the node also proposes on the fixed pad surface, claims the handle
# there (HandleAssigner.expect_at), serves exactly that handle, re-opens it even when its cached
# verdict is final, and asks the ladder with the target's own look budget. Everything after the
# target (crop, ladder call, mapping, two published observations) is the tray path. With no
# station target the proposal surfaces are exactly the tray and the tray path is untouched.
# A station look is served only when the crop fits inside the image: the cycle may leave the arm
# in a pose that does not frame the product, and a crop the frame cut names nothing (CMB-126,
# evidence/cmb-126-station/LOOK-DIAGNOSIS.md).
#
# LABEL SOURCES. ``identity_source`` is ``learned`` (the ladder) or ``ground_truth`` (the same
# geometry and handles, the SKU taken from the manifest: for isolating the ladder's cost). The
# ``class`` source is the legacy C++ duty and does not run this node.

from __future__ import annotations

import copy
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import sys
import time
from typing import Any

from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from restocker_interfaces.msg import ObjectObservation, TrayProductReplaced
from restocker_interfaces.srv import IdentifyObject
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros

from restocker_perception.proposals.geometry import (
    STATION_PAD_CENTER_WORLD_XYZ_M,
    STATION_PAD_SIZE_XY_M,
    CameraModel,
    ProposalConfig,
    propose,
    station_surface,
    tray_surface,
)
from restocker_perception.tray import mapping, station, station_dump
from restocker_perception.tray.handles import HandleAssigner, load_manifest

FINAL_STATUSES = (mapping.STATUS_IDENTIFIED, mapping.STATUS_NEEDS_HUMAN, mapping.STATUS_UNKNOWN)

# How often (s) a waiting station look may write its diagnostic record, and how many records one
# look may write: a look that waits for the camera to settle ticks at the frame rate.
STATION_DUMP_INTERVAL_S = 0.5
STATION_DUMP_MAX_RECORDS = 40


def rgb_of(colour: Image) -> np.ndarray:
    """Return the colour frame as an (H, W, 3) RGB array (gazebo publishes bgr8)."""
    rgb = np.frombuffer(colour.data, dtype=np.uint8).reshape(colour.height, colour.width, -1)
    if colour.encoding == "bgr8":
        rgb = rgb[..., ::-1]
    return rgb


@dataclass
class _Verdict:
    final: bool
    fields: dict[str, Any]
    position: tuple[float, float]
    status: int


@dataclass
class _Target:
    x: float
    y: float
    received: float
    state: str = "waiting"  # waiting | pending | done
    future: Any = None
    handle: str = ""
    proposal: Any = None
    sent: float = 0.0
    result_fields: dict[str, Any] | None = None
    published: int = 0
    # Station look only: the ladder budget this request carries (looks, first included), and the
    # radius around the announced pad point in which the product may be (the claim radius).
    look_budget: int = station.DEFAULT_LOOK_BUDGET
    radius_m: float = 0.0
    # Station look only: the pad point's z (the target point, for the diagnostic record).
    z: float = 0.0
    # Station look only: the last camera pose a look was refused from (the product was not framed)
    # and why, so the same view is not judged again until the arm moves.
    refused_pose: tuple[float, ...] | None = None
    refused_reason: str = ""
    # Station look only: the station gate applies to this verdict (the flavour-word rule), the
    # ladder state starts fresh per face, and the tray path's calibrated policy is left alone.
    station: bool = False
    # Station diagnostic dump (off by default): the served look's record and file stem, so the
    # verdict can be appended to the same record once the ladder answers.
    dump_record: dict | None = None
    dump_name: str = ""


@dataclass
class _Stats:
    frames: int = 0
    frames_with_proposals: int = 0
    overview_published: int = 0
    confirm_published: int = 0
    identify_calls: int = 0
    identify_latency_s: list[float] = field(default_factory=list)
    # Where frames go (CMB-117B): the first overview windows of a run were empty and nothing said
    # why.
    tf_failures: int = 0
    tf_future_fallbacks: int = 0
    unassigned_proposals: int = 0
    too_close_for_overview: int = 0
    lag_sum_s: float = 0.0
    lag_max_s: float = 0.0


class LearnedTrayPerception(Node):
    """Both tray duties on one set of proposals."""

    def __init__(self, **node_options) -> None:
        super().__init__("learned_tray_perception", **node_options)
        for name, default in (
            ("planning_frame", "world"),
            ("colour_topic", "/wrist_camera/image"),
            ("depth_topic", "/wrist_camera/depth_image"),
            ("camera_info_topic", "/wrist_camera/camera_info"),
            ("overview_topic", "/perception/tray_candidates"),
            ("confirm_topic", "/perception/object_observations"),
            ("target_topic", "/perception/tray_confirm_target"),
            ("station_target_topic", station.DEFAULT_TARGET_TOPIC),
            # CMB-126 pins: the pad's top centre and size in the planning frame (DESIGN.md states
            # them in the shelf frame; the shelf stands 0.55 m in front of and 0.75 m below world).
            ("station_pad_center_world_xyz_m", list(STATION_PAD_CENTER_WORLD_XYZ_M)),
            ("station_pad_size_xy_m", list(STATION_PAD_SIZE_XY_M)),
            ("station_look_budget", station.DEFAULT_LOOK_BUDGET),
            # CMB-126 diagnostic: write every station look's frame, crop and numbers here.
            # Off by default; RESTOCKER_STATION_DUMP_DIR stands in when the parameter is empty.
            ("station_dump_dir", os.environ.get("RESTOCKER_STATION_DUMP_DIR", "")),
            ("replaced_topic", "/perception/tray_product_replaced"),
            ("overview_backend_name", "wrist_rgbd_tray_overview"),
            ("confirm_backend_name", "wrist_rgbd_tray_confirm"),
            ("backend_version", "learned-1.0.0"),
            ("object_manifest_path", ""),
            ("sku_map_path", ""),
            ("identity_source", "learned"),
            ("identify_service", "/identify_object"),
            ("identify_timeout_s", 90.0),
            ("association_radius_m", 0.035),
            ("ambiguity_margin_m", 0.020),
            ("max_rate_hz", 4.0),
            ("confirm_max_range_m", 1.20),
            ("overview_min_range_m", 0.20),
            ("settle_window_s", 0.4),
            ("settle_translation_m", 0.003),
            ("settle_rotation_deg", 0.3),
            ("target_radius_m", 0.03),
            ("target_hold_radius_m", 0.105),
            ("ingest_interval_s", 2.0),
            ("target_max_age_s", 240.0),
            ("transform_timeout_s", 0.1),
            ("max_future_gap_s", 0.06),
            ("crop_dump_dir", ""),
        ):
            self.declare_parameter(name, default)
        get = lambda n: self.get_parameter(n).value  # noqa: E731
        self._frame = str(get("planning_frame"))
        self._source = str(get("identity_source"))
        if self._source not in ("learned", "ground_truth"):
            raise ValueError("identity_source must be learned or ground_truth for this node")
        if not get("object_manifest_path"):
            raise ValueError("object_manifest_path is required (instance handles)")
        manifest = load_manifest(get("object_manifest_path"))
        self._manifest = {o.source_object_id: o for o in manifest}
        self._assigner = HandleAssigner(
            manifest, float(get("association_radius_m")), float(get("ambiguity_margin_m"))
        )
        self._sku_map = mapping.load_sku_map(get("sku_map_path")) if get("sku_map_path") else {}
        if self._source == "learned" and not self._sku_map:
            raise ValueError("sku_map_path is required for identity_source learned")
        self._config = ProposalConfig()
        self._surface = tray_surface()
        pad_center = [float(v) for v in get("station_pad_center_world_xyz_m")]
        pad_size = [float(v) for v in get("station_pad_size_xy_m")]
        if len(pad_center) != 3 or len(pad_size) != 2:
            raise ValueError("station pad centre must be xyz and its size xy")
        self._station_surface = station_surface(
            (pad_center[0], pad_center[1], pad_center[2]), (pad_size[0], pad_size[1])
        )
        self._station_budget = max(1, int(get("station_look_budget")))
        self._station_dump_dir = str(get("station_dump_dir"))
        self._station_look_seq = 0
        self._station_dump_frames = 0
        self._station_dump_last = 0.0
        self._stats = _Stats()
        self._verdicts: dict[str, _Verdict] = {}
        self._last_ingest: dict[str, float] = {}
        self._last_confirm: dict[str, ObjectObservation] = {}
        self._target: _Target | None = None
        self._station_target: _Target | None = None
        self._colour: dict[tuple[int, int], Image] = {}
        self._info: CameraInfo | None = None
        self._poses: list[tuple[float, np.ndarray]] = []
        self._last_processed = 0.0

        self._tf = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf, self, spin_thread=True)
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self._overview_pub = self.create_publisher(ObjectObservation, get("overview_topic"), qos)
        self._confirm_pub = self.create_publisher(ObjectObservation, get("confirm_topic"), qos)
        self.create_subscription(CameraInfo, get("camera_info_topic"), self._on_info, sensor_qos)
        self.create_subscription(Image, get("colour_topic"), self._on_colour, sensor_qos)
        self.create_subscription(Image, get("depth_topic"), self._on_depth, sensor_qos)
        self.create_subscription(PointStamped, get("target_topic"), self._on_target, qos)
        self.create_subscription(
            TrayProductReplaced, get("station_target_topic"), self._on_station_target, qos
        )
        self.create_subscription(
            TrayProductReplaced, get("replaced_topic"), self._on_replaced, qos
        )
        self._client = None
        if self._source == "learned":
            self._client = self.create_client(IdentifyObject, get("identify_service"))
        self.create_timer(30.0, self._log_stats)
        self.get_logger().info(
            f"learned_tray_perception: identity_source={self._source}, "
            f"{len(manifest)} manifest tray object(s), {len(self._sku_map)} registered product(s)"
        )

    # ------------------------------------------------------------------ inputs
    def _on_info(self, message: CameraInfo) -> None:
        self._info = message

    def _on_colour(self, message: Image) -> None:
        key = (message.header.stamp.sec, message.header.stamp.nanosec)
        self._colour[key] = message
        while len(self._colour) > 6:
            self._colour.pop(next(iter(self._colour)))

    def _on_target(self, message: PointStamped) -> None:
        self._target = _Target(message.point.x, message.point.y, time.monotonic(), state="waiting")
        self.get_logger().info(
            f"confirm target announced at ({message.point.x:.3f}, {message.point.y:.3f})"
        )

    def _on_station_target(self, message: TrayProductReplaced) -> None:
        """One station look at the pad: claim the handle there and serve it (CMB-126)."""
        if message.is_final:
            self._station_target = None
            # The look's handle has left the pad: retire it, not just end its search. A reference
            # left at the pad makes the next product set down there ambiguous with a product that
            # has gone (CMB-126 attempt 15: 004_01 shadowed 004_04's look).
            retired = self._assigner.retire(message.source_object_id)
            self.get_logger().info(
                f"station confirm target cancelled; handle {message.source_object_id} retired"
                f"{'' if retired else ' (not in the manifest)'}"
            )
            return
        target = station.target_from_message(
            message,
            default_budget=self._station_budget,
            default_claim_radius_m=float(self.get_parameter("target_radius_m").value),
        )
        if target is None:
            self.get_logger().warning("station target ignored: no handle or no usable pad point")
            return
        claimed = self._assigner.expect_at(
            target.handle, (target.x, target.y), target.claim_radius_m
        )
        self._station_look_seq += 1
        self._station_dump_frames = 0
        self._station_dump_last = 0.0
        self._station_target = _Target(
            target.x,
            target.y,
            time.monotonic(),
            state="waiting",
            handle=target.handle,
            look_budget=target.look_budget,
            radius_m=target.claim_radius_m,
            z=target.z,
            station=True,
        )
        # The pad is where the arm has just set the product down: the world state's pad gate waits
        # for the product there, so announce the pose. The announcement is a *hint*: it carries no
        # identity at all and is marked as one, because a station look's answer must come from a
        # fresh identify call for this look, never from the tray verdict cached for the handle
        # (review B1: the stale tray needs_human was consumed as the station answer at step 0).
        self._announce_station_hint(target.handle, message)
        self.get_logger().info(
            f"station target {target.handle} at ({target.x:.3f}, {target.y:.3f}) "
            f"budget {target.look_budget} look(s), claim radius {target.claim_radius_m:.3f} m"
            f"{'' if claimed else ' (handle not in the manifest)'}"
        )

    def _on_replaced(self, message: TrayProductReplaced) -> None:
        """Keep naming a turned product at the new pose where it was set down."""
        name = message.source_object_id
        if message.is_final:
            moved = (
                math.hypot(
                    message.placed.x - message.origin.x, message.placed.y - message.origin.y
                )
                > 0.01
            )
            self._assigner.settle_move(
                name, (message.placed.x, message.placed.y) if moved else None
            )
        else:
            if message.placed_tolerance_m > 0.0:
                # Staged: the arm's plan says where it is set down, however far from where it
                # stood.
                self._assigner.expect_at(
                    name,
                    (message.placed.x, message.placed.y),
                    float(message.placed_tolerance_m),
                )
            else:
                self._assigner.expect_move(name, float(message.expect_within_m))
            self._announce_placed(name, message)
        self.get_logger().info(
            f"{name} replaced ({'final' if message.is_final else 'released'}): "
            f"from ({message.origin.x:.3f}, {message.origin.y:.3f}) "
            f"to ({message.placed.x:.3f}, {message.placed.y:.3f})"
        )

    def _announce_placed(self, name: str, message: TrayProductReplaced) -> None:
        """
        Tell the world state where the arm has set a *tray* product down.

        The arm's own placement is known as well as the commanded pose: the world state must hold
        the product there before the arm backs away, or its stale pose in the planning scene
        collides with the gripper. This is the single authorized publisher of object poses, so the
        product's last published observation is re-sent at the placed position; the next camera
        look replaces it with a measured pose. A station look must NOT use this: it would republish
        the tray verdict on the station topic and answer the look with it (review B1); station
        targets use ``_announce_station_hint``.
        """
        last = self._last_confirm.get(name)
        if last is None:
            return
        moved = math.hypot(
            message.placed.x - message.origin.x, message.placed.y - message.origin.y
        )
        if moved < 0.01:
            return
        hint = copy.deepcopy(last)
        hint.header.stamp = self.get_clock().now().to_msg()
        hint.pose.pose.position.x = float(message.placed.x)
        hint.pose.pose.position.y = float(message.placed.y)
        self._confirm_pub.publish(hint)
        self.get_logger().info(
            f"{name} placed at ({message.placed.x:.3f}, {message.placed.y:.3f}): pose published"
        )

    def _announce_station_hint(self, name: str, message: TrayProductReplaced) -> None:
        """
        Tell the world state where a station look's product stands, and nothing else.

        The station look answers with a fresh identify call; the pad pose the world-state gate
        waits on is a pose hint, so it carries no identity and is marked (``station.placed_hint``).
        Republishing the tray's last confirm here let the station node accept the tray's stale
        needs_human/not_yet verdict as the look's answer (review B1).
        """
        last = self._last_confirm.get(name)
        if last is None:
            return
        hint = station.station_hint_for(
            last,
            message,
            tray_floor_z=self._surface.floor_a,
            pad_floor_z=self._station_surface.floor_a,
        )
        hint.header.stamp = self.get_clock().now().to_msg()
        self._confirm_pub.publish(hint)
        self.get_logger().info(
            f"{name} placed at ({message.placed.x:.3f}, {message.placed.y:.3f}, "
            f"{hint.pose.pose.position.z:.3f}): pose hint published (no identity)"
        )

    def _on_depth(self, message: Image) -> None:
        now = time.monotonic()
        if now - self._last_processed < 1.0 / float(self.get_parameter("max_rate_hz").value):
            return
        if self._info is None:
            return
        key = (message.header.stamp.sec, message.header.stamp.nanosec)
        colour = self._colour.get(key)
        if colour is None or message.encoding != "32FC1":
            return
        self._last_processed = now
        try:
            self._process(message, colour)
        except Exception as error:  # noqa: BLE001 - a bad frame must not end the duty
            self.get_logger().error(f"frame skipped: {error!r}")

    # ------------------------------------------------------------------ frame
    def _camera(self, message: Image) -> CameraModel | None:
        try:
            transform = self._tf.lookup_transform(
                self._frame,
                message.header.frame_id,
                message.header.stamp,
                timeout=rclpy.duration.Duration(
                    seconds=float(self.get_parameter("transform_timeout_s").value)
                ),
            )
        except tf2_ros.TransformException as error:
            transform = None
            if isinstance(error, tf2_ros.ExtrapolationException):
                # The newest transform may be a few tens of ms older than the image (CMB-117B).
                try:
                    latest = self._tf.lookup_transform(
                        self._frame, message.header.frame_id, rclpy.time.Time()
                    )
                    latest_s = latest.header.stamp.sec + latest.header.stamp.nanosec * 1e-9
                    image_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
                    if mapping.within_future_gap(
                        image_s, latest_s, float(self.get_parameter("max_future_gap_s").value)
                    ):
                        transform = latest
                        self._stats.tf_future_fallbacks += 1
                except tf2_ros.TransformException:
                    transform = None
            if transform is None:
                self._stats.tf_failures += 1
                self.get_logger().warning(
                    f"no camera transform: {error}", throttle_duration_sec=5.0
                )
                return None
        t, q = transform.transform.translation, transform.transform.rotation
        k = self._info.k
        return CameraModel(
            fx=k[0],
            fy=k[4],
            cx=k[2],
            cy=k[5],
            width=int(message.width),
            height=int(message.height),
            pose_world=(t.x, t.y, t.z, q.x, q.y, q.z, q.w),
        )

    def _settled(self, camera: CameraModel, stamp: float) -> bool:
        pose = np.array(camera.pose_world)
        self._poses.append((stamp, pose))
        window = float(self.get_parameter("settle_window_s").value)
        self._poses = [(t, p) for t, p in self._poses if stamp - t <= window + 1.0]
        past = [(t, p) for t, p in self._poses if stamp - t >= window]
        if not past:
            return False
        _, earlier = past[-1]
        move = float(np.linalg.norm(pose[:3] - earlier[:3]))
        dot = abs(
            float(np.dot(pose[3:7], earlier[3:7]))
            / (np.linalg.norm(pose[3:7]) * np.linalg.norm(earlier[3:7]))
        )
        angle = math.degrees(2.0 * math.acos(min(1.0, dot)))
        return move <= float(self.get_parameter("settle_translation_m").value) and angle <= float(
            self.get_parameter("settle_rotation_deg").value
        )

    def _process(self, depth_message: Image, colour_message: Image) -> None:
        self._stats.frames += 1
        lag = (
            self.get_clock().now() - rclpy.time.Time.from_msg(depth_message.header.stamp)
        ).nanoseconds * 1e-9
        self._stats.lag_sum_s += lag
        self._stats.lag_max_s = max(self._stats.lag_max_s, lag)
        camera = self._camera(depth_message)
        if camera is None:
            return
        depth = np.frombuffer(depth_message.data, dtype=np.float32).reshape(
            depth_message.height, depth_message.width
        )
        surfaces = (
            [self._surface]
            if self._station_target is None
            else [self._surface, self._station_surface]
        )
        proposals = propose(depth, camera, surfaces, self._config).proposals
        stamp_s = depth_message.header.stamp.sec + depth_message.header.stamp.nanosec * 1e-9
        settled = self._settled(camera, stamp_s)
        if not proposals:
            return
        self._stats.frames_with_proposals += 1
        handles = self._assigner.assign([p.centre_world for p in proposals])
        cam_xyz = np.array(camera.pose_world[:3])
        max_range = float(self.get_parameter("confirm_max_range_m").value)
        min_range = float(self.get_parameter("overview_min_range_m").value)
        close = []
        for proposal, handle in zip(proposals, handles, strict=True):
            if handle is None:
                self._stats.unassigned_proposals += 1
                continue
            x, y, z = mapping.pose_of(proposal)
            distance = float(np.linalg.norm(np.array([x, y, z]) - cam_xyz))
            entry = (proposal, handle, distance)
            # Only the tray surface feeds the overview candidates topic: a pad proposal is the
            # station cycle's product, and a tray survey must never pick it up as a tray candidate.
            if proposal.surface == self._surface.name:
                if distance >= min_range:
                    self._publish(self._overview_pub, depth_message, entry, overview=True)
                else:
                    self._stats.too_close_for_overview += 1
            if distance <= max_range:
                close.append(entry)
        self._serve_target(colour_message, camera, close, settled, depth_message)
        if not settled:
            return
        target = self._target if self._target and self._target.state != "done" else None
        station_target = (
            self._station_target
            if self._station_target and self._station_target.state != "done"
            else None
        )
        hold = float(self.get_parameter("target_hold_radius_m").value)
        for entry in close:
            if target is not None and (
                entry[1].source_object_id == target.handle
                or math.hypot(
                    entry[0].centre_world[0] - target.x, entry[0].centre_world[1] - target.y
                )
                <= hold
            ):
                # Nothing within the survey's association radius of the target is published
                # until its verdict is: the survey would take a neighbour's observation for it.
                continue
            if station_target is not None and (
                entry[1].source_object_id == station_target.handle
                or math.hypot(
                    entry[0].centre_world[0] - station_target.x,
                    entry[0].centre_world[1] - station_target.y,
                )
                <= hold
            ):
                # The station's product is the station cycle's to read, not a bystander to ingest.
                continue
            if not self._ingestible(entry):
                continue
            # A tray holds dozens of products: each is re-observed every few seconds, not at the
            # frame rate, or the world state's request handling starves (CMB-117).
            handle_id = entry[1].source_object_id
            now_s = time.monotonic()
            if now_s - self._last_ingest.get(handle_id, -1e9) < float(
                self.get_parameter("ingest_interval_s").value
            ):
                continue
            self._last_ingest[handle_id] = now_s
            self._publish(self._confirm_pub, depth_message, entry, overview=False)

    def _ingestible(self, entry) -> bool:
        """
        Whether the world state can hold this object: the planning scene needs its geometry.

        A catalogued cylinder has a class fallback, so it is held pose-only. A box is never
        published: the world state's snapshot decoder (ros_conversions.cpp) accepts classes up to
        the large bottle, so one box object makes every snapshot invalid and the campaign
        blocks; and a blob or contoured bottle has no class at all, which makes the planning scene
        projection refuse the whole world state. Those objects are the overhead depth obstacle
        node's to report; the duty leaves them out of the ingest topic.
        """
        proposal, _, _ = entry
        return mapping.product_class_of(proposal) in (
            mapping.PRODUCT_CLASS_CAN,
            mapping.PRODUCT_CLASS_SMALL_BOTTLE,
            mapping.PRODUCT_CLASS_LARGE_BOTTLE,
        )

    # ------------------------------------------------------------------ station diagnostics
    def _station_dump(
        self,
        target: _Target,
        camera,
        close,
        settled: bool,
        stage: str,
        reason: str = "",
        chosen_entry=None,
        request_dump=None,
    ):
        """
        Write one diagnostic record of a station look (CMB-126; a no-op without a dump dir).

        ``stage`` "waiting" records why the look has not been served yet (throttled); "served"
        records the exact frame and crop the ladder is about to read.
        """
        if not self._station_dump_dir:
            return None
        now = time.monotonic()
        if stage == "waiting":
            if self._station_dump_frames >= STATION_DUMP_MAX_RECORDS or (
                now - self._station_dump_last < STATION_DUMP_INTERVAL_S
            ):
                return None
            self._station_dump_last = now
        self._station_dump_frames += 1
        intrinsics = {
            "fx": camera.fx,
            "fy": camera.fy,
            "cx": camera.cx,
            "cy": camera.cy,
        }
        candidates = [
            station_dump.candidate_record(
                proposal, handle, distance, intrinsics, camera.pose_world
            )
            for proposal, handle, distance in close
        ]
        chosen = None
        if chosen_entry is not None:
            chosen = station_dump.candidate_record(
                chosen_entry[0], chosen_entry[1], chosen_entry[2], intrinsics, camera.pose_world
            )
        record = station_dump.look_record(
            stage=stage,
            handle=target.handle,
            target_xyz=(target.x, target.y, target.z),
            claim_radius_m=target.radius_m,
            look_budget=target.look_budget,
            pad=self._station_surface,
            camera_pose_world=camera.pose_world,
            intr=intrinsics,
            image_shape=(int(camera.height), int(camera.width)),
            settled=settled,
            reason=reason,
            candidates=candidates,
            chosen=chosen,
            crop=None if request_dump is None else request_dump.get("crop"),
        )
        name = f"look_{self._station_look_seq:02d}_{self._station_dump_frames:02d}"
        station_dump.write_record(
            self._station_dump_dir,
            name,
            record,
            full_rgb=None if request_dump is None else request_dump.get("full_rgb"),
            crop_rgb=None if request_dump is None else request_dump.get("crop_rgb"),
        )
        if request_dump is not None:
            request_dump.pop("full_rgb", None)
            request_dump.pop("crop_rgb", None)
            request_dump["record"] = record
        if stage == "served":
            target.dump_name = name
            target.dump_record = record
        self.get_logger().info(
            f"station look dumped as {name}"
            + (
                ""
                if chosen is None
                else f" (u={chosen['u']}, v={chosen['v']}, depth={chosen['depth_m']} m)"
            )
        )
        return request_dump if request_dump is not None else record

    # ------------------------------------------------------------------ identity
    def _serve_target(self, colour, camera, close, settled, depth_message) -> None:
        if self._station_target is not None and self._station_target.state != "done":
            self._serve_station(colour, camera, close, settled, depth_message)
            return
        target = self._target
        if target is None or target.state == "done":
            return
        radius = float(self.get_parameter("target_radius_m").value)
        if time.monotonic() - target.received > float(
            self.get_parameter("target_max_age_s").value
        ):
            target.state = "done"
            return
        if target.state == "waiting":
            if not settled:
                self.get_logger().info(
                    "target waits: the camera has not settled", throttle_duration_sec=5.0
                )
                return
            near = [
                e
                for e in close
                if math.hypot(e[0].centre_world[0] - target.x, e[0].centre_world[1] - target.y)
                <= radius
            ]
            if not near:
                nearest = min(
                    (
                        math.hypot(
                            e[0].centre_world[0] - target.x, e[0].centre_world[1] - target.y
                        )
                        for e in close
                    ),
                    default=float("nan"),
                )
                self.get_logger().info(
                    f"target waits: no close proposal within {radius} m of the target "
                    f"({len(close)} close, nearest {nearest:.3f} m)",
                    throttle_duration_sec=5.0,
                )
                return
            proposal, handle, distance = min(
                near,
                key=lambda e: math.hypot(
                    e[0].centre_world[0] - target.x, e[0].centre_world[1] - target.y
                ),
            )
            target.handle, target.proposal = handle.source_object_id, proposal
            cached = self._verdicts.get(target.handle)
            if self._source == "ground_truth":
                target.result_fields = mapping.ground_truth_identity(handle.sku)
                target.state = "pending"
                return
            if cached is not None and cached.final:
                target.result_fields = cached.fields
                target.state = "pending"
                return
            if not self._client.service_is_ready():
                self.get_logger().warning("identity service not ready", throttle_duration_sec=5.0)
                return
            request = self._request(colour, camera, proposal, handle, distance, cached)
            if request is None:
                self.get_logger().warning(
                    "crop too small for the ladder; waiting for a closer view"
                )
                return
            target.future = self._client.call_async(request)
            target.sent = time.monotonic()
            target.state = "pending"
            self._stats.identify_calls += 1
            return
        if target.state == "pending":
            if target.result_fields is None and target.future is not None:
                if target.future.done():
                    self._finish_identify(target)
                elif time.monotonic() - target.sent > float(
                    self.get_parameter("identify_timeout_s").value
                ):
                    target.result_fields = mapping.identity_from_reply(
                        target.proposal, None, self._sku_map, self._config
                    )
                    self.get_logger().error("identity service timed out")
            if target.result_fields is not None:
                entry = next((e for e in close if e[1].source_object_id == target.handle), None)
                if entry is None:
                    return
                self._publish(
                    self._confirm_pub,
                    depth_message,
                    entry,
                    overview=False,
                    override=target.result_fields,
                )
                target.published += 1
                if target.published >= 2:
                    target.state = "done"

    def _serve_station(self, colour, camera, close, settled, depth_message) -> None:
        """
        One station look: the announced handle at the pad, re-opened and asked with its budget.

        Unlike the tray target, the handle is given rather than assigned from the nearest
        proposal, and a cached final verdict does not short-circuit the ask: the cycle exists to
        read the product again after a turn. The look rides whatever pose the arm is in, so it is
        served only when the crop the ladder would read fits inside the image; a fragment is
        refused with its numbers rather than spent on the ladder (CMB-126, LOOK-DIAGNOSIS.md).
        """
        target = self._station_target
        if target is None or target.state == "done":
            return
        if time.monotonic() - target.received > float(
            self.get_parameter("target_max_age_s").value
        ):
            target.state = "done"
            self.get_logger().warning(
                f"station target {target.handle} expired after "
                f"{float(self.get_parameter('target_max_age_s').value):.0f}s"
            )
            return
        radius = (
            target.radius_m
            if target.radius_m > 0.0
            else float(self.get_parameter("target_radius_m").value)
        )
        if target.state == "waiting":
            if not settled:
                self.get_logger().info(
                    "station target waits: the camera has not settled", throttle_duration_sec=5.0
                )
                self._station_dump(
                    target, camera, close, settled, "waiting", reason="camera not settled"
                )
                return
            entry = next(
                (e for e in close if e[1].source_object_id == target.handle),
                None,
            )
            if entry is None:
                self.get_logger().info(
                    f"station target waits: {target.handle} is not proposed at the pad "
                    f"({len(close)} close)",
                    throttle_duration_sec=5.0,
                )
                self._station_dump(
                    target,
                    camera,
                    close,
                    settled,
                    "waiting",
                    reason=f"{target.handle} is not proposed at the pad",
                )
                return
            offset = math.hypot(
                entry[0].centre_world[0] - target.x, entry[0].centre_world[1] - target.y
            )
            if offset > radius:
                self.get_logger().info(
                    f"station target waits: {target.handle} is {offset:.3f} m from the pad point",
                    throttle_duration_sec=5.0,
                )
                self._station_dump(
                    target,
                    camera,
                    close,
                    settled,
                    "waiting",
                    chosen_entry=entry,
                    reason=f"proposal is {offset:.3f} m from the pad point (radius {radius:.3f})",
                )
                return
            target.proposal = entry[0]
            # The station look rides whatever pose the cycle leaves the arm in, so the product may
            # not be in the frame at all (CMB-126: the set-down/release pose is a horizontal side
            # grasp, which puts the can's centre 147 px above a 720 px image and hands the ladder
            # its top face). A crop the image edge cuts is a fragment: refuse it here, say so with
            # the numbers, and spend no look on it.
            x, y, z = mapping.pose_of(entry[0])
            projection = mapping.project_centre(
                (x, y, z), camera.pose_world, camera.fx, camera.fy, camera.cx, camera.cy
            )
            if (
                projection is not None
                and target.refused_pose is not None
                and station.same_view(target.refused_pose, camera.pose_world)
            ):
                self.get_logger().info(
                    f"station target {target.handle} is still not framed from this viewpoint: "
                    f"{target.refused_reason}",
                    throttle_duration_sec=5.0,
                )
                return
            if projection is not None:
                radius_m = max(entry[0].radius_m, 0.02)
                extent_m = max(2.0 * radius_m, entry[0].height_m)
                fits, why = mapping.crop_fits(
                    (projection[0], projection[1]),
                    mapping.crop_side_px(extent_m, camera.fx, projection[2]),
                    (int(camera.height), int(camera.width)),
                )
                if not fits:
                    target.refused_pose = tuple(float(v) for v in camera.pose_world)
                    target.refused_reason = why
                    self.get_logger().warning(
                        f"station look for {target.handle} refused: the station viewpoint does "
                        f"not frame the product - {why}; no ladder call was spent (the cycle must "
                        f"command a confirm viewpoint of the pad before the look)"
                    )
                    self._station_dump(
                        target,
                        camera,
                        close,
                        settled,
                        "waiting",
                        chosen_entry=entry,
                        reason=f"not framed: {why}",
                    )
                    return
            cached = self._verdicts.get(target.handle)
            if not station.reopens_finished(
                bool(cached is not None and cached.final), station=True
            ):
                target.result_fields = cached.fields
                target.state = "pending"
                return
            if self._source == "ground_truth":
                target.result_fields = mapping.ground_truth_identity(entry[1].sku)
                target.state = "pending"
                return
            if not self._client.service_is_ready():
                self.get_logger().warning("identity service not ready", throttle_duration_sec=5.0)
                return
            request_dump: dict | None = {} if self._station_dump_dir else None
            request = self._request(
                colour,
                camera,
                entry[0],
                entry[1],
                entry[2],
                cached,
                look_budget=target.look_budget,
                dump=request_dump,
                force_reset=True,
            )
            if request is None:
                self.get_logger().warning(
                    "crop too small for the station ladder; waiting for a closer view"
                )
                reason = (
                    "crop refused"
                    if request_dump is None
                    else request_dump.get("reject", "crop refused")
                )
                self._station_dump(
                    target, camera, close, settled, "waiting", chosen_entry=entry, reason=reason
                )
                return
            if request_dump is not None:
                self._station_dump(
                    target,
                    camera,
                    close,
                    settled,
                    "served",
                    chosen_entry=entry,
                    request_dump=request_dump,
                )
            target.future = self._client.call_async(request)
            target.sent = time.monotonic()
            target.state = "pending"
            self._stats.identify_calls += 1
            return
        if target.state == "pending":
            if target.result_fields is None and target.future is not None:
                if target.future.done():
                    self._finish_identify(target)
                elif time.monotonic() - target.sent > float(
                    self.get_parameter("identify_timeout_s").value
                ):
                    target.result_fields = mapping.identity_from_reply(
                        target.proposal, None, self._sku_map, self._config
                    )
                    self.get_logger().error("station identity service timed out")
            if target.result_fields is not None:
                entry = next((e for e in close if e[1].source_object_id == target.handle), None)
                if entry is None:
                    return
                self._publish(
                    self._confirm_pub,
                    depth_message,
                    entry,
                    overview=False,
                    override=target.result_fields,
                )
                target.published += 1
                if target.published >= 2:
                    target.state = "done"

    def _request(
        self,
        colour,
        camera,
        proposal,
        handle,
        distance,
        cached,
        look_budget=None,
        dump=None,
        force_reset=False,
    ):
        rgb = rgb_of(colour)
        x, y, z = mapping.pose_of(proposal)
        projection = mapping.project_centre(
            (x, y, z), camera.pose_world, camera.fx, camera.fy, camera.cx, camera.cy
        )
        if projection is None or projection[2] <= 0.05:
            if dump is not None:
                dump["reject"] = "proposal is behind the camera or inside the near clip"
            return None
        u, v, depth_m = projection
        radius = max(proposal.radius_m, 0.02)
        extent = max(2.0 * radius, proposal.height_m)
        geometry = mapping.crop_geometry(
            (u, v), float(depth_m), camera.fx, extent, radius, rgb.shape[:2]
        )
        if geometry is None:
            if dump is not None:
                dump["reject"] = (
                    f"crop_geometry refused at (u={u:.1f}, v={v:.1f}) depth "
                    f"{float(depth_m):.3f} m extent {extent:.3f} m"
                )
            return None
        (x0, y0, x1, y1), half_width = geometry
        crop = np.ascontiguousarray(rgb[y0:y1, x0:x1, :3])
        if dump is not None:
            side_px = mapping.crop_side_px(extent, camera.fx, depth_m)
            dump.update(
                {
                    "u": round(float(u), 2),
                    "v": round(float(v), 2),
                    "depth_m": round(float(depth_m), 5),
                    "radius_m": round(float(radius), 5),
                    "extent_m": round(float(extent), 5),
                    "crop": {
                        "box": [int(x0), int(y0), int(x1), int(y1)],
                        "side_px_requested": round(float(side_px), 1),
                        "side_px_cut": [int(x1 - x0), int(y1 - y0)],
                        "clipped": bool(
                            x0 == 0 or y0 == 0 or x1 == rgb.shape[1] or y1 == rgb.shape[0]
                        ),
                        "half_width_px": round(float(half_width), 2),
                        "image_shape": [int(rgb.shape[0]), int(rgb.shape[1])],
                    },
                    "crop_rgb": crop,
                    "full_rgb": rgb,
                    "request": {
                        "object_key": handle.source_object_id,
                        "reset": bool(
                            cached is not None
                            and math.hypot(cached.position[0] - x, cached.position[1] - y) > 0.04
                        ),
                        "max_relooks": -1
                        if look_budget is None
                        else station.max_relooks(look_budget),
                        "camera_azimuth_deg": round(
                            float(mapping.azimuth_deg(tuple(camera.pose_world[:2]), (x, y))), 3
                        ),
                    },
                }
            )
        dump_dir = str(self.get_parameter("crop_dump_dir").value)
        if dump_dir:
            import cv2  # noqa: PLC0415

            Path(dump_dir).mkdir(parents=True, exist_ok=True)
            name = handle.source_object_id.replace(":", "_")
            cv2.imwrite(str(Path(dump_dir) / f"{name}_{int(time.time())}.png"), crop[..., ::-1])
        image = Image()
        image.height, image.width = int(crop.shape[0]), int(crop.shape[1])
        image.encoding, image.step = "rgb8", int(crop.shape[1] * 3)
        image.data = crop.tobytes()
        request = IdentifyObject.Request()
        request.object_key = handle.source_object_id
        moved = (
            cached is not None
            and math.hypot(cached.position[0] - x, cached.position[1] - y) > 0.04
        )
        # A station look is its own face: it starts a fresh ladder state, so an earlier face's
        # tokens (a misread that contradicts this product, CMB-126 B14) cannot suppress this one.
        # The tray keeps its accumulating state and its move-test reset.
        request.reset = bool(force_reset or moved)
        request.crops = [image]
        request.half_width_px = [float(half_width)]
        request.camera_azimuth_deg = [
            float(mapping.azimuth_deg(tuple(camera.pose_world[:2]), (x, y)))
        ]
        request.max_relooks = -1 if look_budget is None else station.max_relooks(look_budget)
        return request

    def _finish_identify(self, target: _Target) -> None:
        elapsed = time.monotonic() - target.sent
        self._stats.identify_latency_s.append(elapsed)
        try:
            response = target.future.result()
            reply = {
                name: getattr(response, name)
                for name in (
                    "status",
                    "sidecar_available",
                    "has_sku",
                    "sku",
                    "rung",
                    "reason",
                    "look_index",
                    "has_turn",
                    "suggested_turn_deg",
                    "guidance_kind",
                    "has_facing",
                    "estimated_facing_deg",
                    "visible_face",
                    "facing_low_confidence",
                    # The text rung's own numbers: the station gate needs them, and the log and
                    # the dump are how a refused name is read back.
                    "text_best_sku",
                    "text_best_score",
                    "text_margin",
                    "text_matched",
                    "shortlist",
                )
            }
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f"identity call failed: {error!r}")
            reply = None
        # CMB-126: the ladder refuses a station name that did not read the flavour word; this only
        # audits the reply for the log and the dump (the tray path's policy is untouched).
        gate_note = ""
        if target.station:
            reply, gate_note = station.gate_named_reply(reply)
            if gate_note:
                self.get_logger().info(f"{target.handle}: {gate_note}")
        fields = mapping.identity_from_reply(target.proposal, reply, self._sku_map, self._config)
        if target.station:
            # The look's own answer: marked so a consumer can tell it from the posed hint and from
            # any periodic tray publish of the same handle (review B1).
            fields = station.mark_station_verdict(fields)
        target.result_fields = fields
        status = int(reply["status"]) if reply else mapping.STATUS_UNKNOWN
        position = target.proposal.centre_world
        self._verdicts[target.handle] = _Verdict(
            final=status in FINAL_STATUSES or reply is None,
            fields=fields,
            position=(position[0], position[1]),
            status=status,
        )
        self.get_logger().info(
            f"verdict for {target.handle}: status={status} "
            f"state={fields['identity_state']} sku={fields['sku'] or '-'} "
            f"reason={fields['identity_reason'][:80]!r} in {elapsed:.1f}s "
            f"guidance[{mapping.guidance_summary(reply)}]"
        )
        if target.dump_record is not None and reply is not None:
            verdict = {
                key: (None if isinstance(value, float) and math.isnan(value) else value)
                for key, value in reply.items()
            }
            verdict["latency_s"] = round(elapsed, 2)
            verdict["identity_state"] = int(fields["identity_state"])
            verdict["identity_reason"] = fields["identity_reason"]
            if target.station:
                verdict["station_gate"] = gate_note or "accepted"
                # A station look resets the ladder state, so look_index 0 means this name came
                # from one face alone (CMB-126 B14).
                verdict["station_single_face"] = int(reply.get("look_index", 0)) == 0
            station_dump.append_verdict(target.dump_record, verdict)
            station_dump.write_record(self._station_dump_dir, target.dump_name, target.dump_record)

    # ------------------------------------------------------------------ output
    def _publish(self, publisher, depth_message, entry, *, overview: bool, override=None) -> None:
        proposal, handle, _ = entry
        observation = ObjectObservation()
        observation.header.stamp = depth_message.header.stamp
        observation.header.frame_id = self._frame
        observation.source_object_id = handle.source_object_id
        base = mapping.pose_fields(proposal)
        observation.product_class = base["product_class"]
        observation.orientation = base["orientation"]
        (
            observation.pose.pose.position.x,
            observation.pose.pose.position.y,
            (observation.pose.pose.position.z),
        ) = base["position"]
        observation.pose.pose.orientation.w = 1.0
        observation.pose.covariance = base["covariance"]
        observation.confidence = float(base["confidence"])
        observation.backend_name = str(
            self.get_parameter(
                "overview_backend_name" if overview else "confirm_backend_name"
            ).value
        )
        observation.backend_version = str(self.get_parameter("backend_version").value)
        observation.status = ObjectObservation.STATUS_OK
        cached = self._verdicts.get(handle.source_object_id)
        if override is not None:
            fields = override
        elif cached is not None and cached.final:
            fields = cached.fields
        elif self._source == "ground_truth":
            fields = mapping.ground_truth_identity(handle.sku)
        else:
            fields = mapping.pose_only_identity()
        observation.has_sku = fields["has_sku"]
        observation.sku = fields["sku"]
        observation.identity_state = fields["identity_state"]
        observation.identity_evidence_kinds = list(fields["identity_evidence_kinds"])
        observation.identity_evidence_scores = list(fields["identity_evidence_scores"])
        observation.identity_reason = fields["identity_reason"]
        publisher.publish(observation)
        if not overview:
            self._last_confirm[handle.source_object_id] = observation
        if overview:
            self._stats.overview_published += 1
        else:
            self._stats.confirm_published += 1

    def _log_stats(self) -> None:
        s = self._stats
        latency = (
            f"{sum(s.identify_latency_s) / len(s.identify_latency_s):.1f}s mean"
            if s.identify_latency_s
            else "-"
        )
        self.get_logger().info(
            f"frames={s.frames} with_proposals={s.frames_with_proposals} "
            f"overview={s.overview_published} confirm={s.confirm_published} "
            f"identify_calls={s.identify_calls} latency={latency} "
            f"handle_refusals={self._assigner.refusals} "
            f"drops[tf_fail={s.tf_failures} tf_future_ok={s.tf_future_fallbacks} "
            f"unassigned={s.unassigned_proposals} too_close={s.too_close_for_overview}] "
            f"lag[mean={s.lag_sum_s / max(s.frames, 1):.3f}s max={s.lag_max_s:.3f}s]"
        )


def main(argv=None) -> int:
    rclpy.init(args=argv if argv is not None else sys.argv)
    node = LearnedTrayPerception()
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
