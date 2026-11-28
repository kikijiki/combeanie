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
# LABEL SOURCES. ``identity_source`` is ``learned`` (the ladder) or ``ground_truth`` (the same
# geometry and handles, the SKU taken from the manifest: for isolating the ladder's cost). The
# ``class`` source is the legacy C++ duty and does not run this node.

from __future__ import annotations

import copy
from dataclasses import dataclass, field
import math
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
    CameraModel,
    ProposalConfig,
    propose,
    tray_surface,
)
from restocker_perception.tray import mapping
from restocker_perception.tray.handles import HandleAssigner, load_manifest

FINAL_STATUSES = (mapping.STATUS_IDENTIFIED, mapping.STATUS_NEEDS_HUMAN, mapping.STATUS_UNKNOWN)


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
        self._stats = _Stats()
        self._verdicts: dict[str, _Verdict] = {}
        self._last_ingest: dict[str, float] = {}
        self._last_confirm: dict[str, ObjectObservation] = {}
        self._target: _Target | None = None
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
        Tell the world state where the arm has just set the product down.

        The arm's own placement is known as well as the commanded pose: the world state must hold
        the product there before the arm backs away, or its stale pose in the planning scene
        collides with the gripper. This is the single authorized publisher of object poses, so the
        product's last published observation is re-sent at the placed position; the next camera
        look replaces it with a measured pose.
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
        proposals = propose(depth, camera, [self._surface], self._config).proposals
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

    # ------------------------------------------------------------------ identity
    def _serve_target(self, colour, camera, close, settled, depth_message) -> None:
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

    def _request(self, colour, camera, proposal, handle, distance, cached):
        rgb = np.frombuffer(colour.data, dtype=np.uint8).reshape(colour.height, colour.width, -1)
        if colour.encoding == "bgr8":
            rgb = rgb[..., ::-1]
        x, y, z = mapping.pose_of(proposal)
        rotation = camera.rotation()
        local = rotation.T @ (np.array([x, y, z]) - np.array(camera.pose_world[:3]))
        if local[2] <= 0.05:
            return None
        u = camera.fx * local[0] / local[2] + camera.cx
        v = camera.fy * local[1] / local[2] + camera.cy
        radius = max(proposal.radius_m, 0.02)
        extent = max(2.0 * radius, proposal.height_m)
        geometry = mapping.crop_geometry(
            (u, v), float(local[2]), camera.fx, extent, radius, rgb.shape[:2]
        )
        if geometry is None:
            return None
        (x0, y0, x1, y1), half_width = geometry
        crop = np.ascontiguousarray(rgb[y0:y1, x0:x1, :3])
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
        request.reset = bool(moved)
        request.crops = [image]
        request.half_width_px = [float(half_width)]
        request.camera_azimuth_deg = [
            float(mapping.azimuth_deg(tuple(camera.pose_world[:2]), (x, y)))
        ]
        request.max_relooks = -1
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
                )
            }
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f"identity call failed: {error!r}")
            reply = None
        fields = mapping.identity_from_reply(target.proposal, reply, self._sku_map, self._config)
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
