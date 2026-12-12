# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""Static geometry and frame tests for the reusable workcell assembly."""

import math
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import pytest
import yaml

SOURCE_DIR = Path(os.environ["RESTOCKER_DESCRIPTION_SOURCE_DIR"])
WORKCELL_XACRO = SOURCE_DIR / "urdf" / "workcell.urdf.xacro"
GEOMETRY_FILE = SOURCE_DIR / "config" / "workcell_geometry.yaml"
CATALOG_FILE = SOURCE_DIR / "config" / "product_collision_catalog.yaml"

# world_from_shelf of the shipped baseline scenario: restocker_gazebo/config/
# baseline_products.yaml `workcell_pose`. Copied, not imported: a description test must not
# depend on the simulator package (same rule as test_robot_description.py).
WORKCELL_POSE = (0.0, 0.55, 0.75, 0.0, 0.0, 0.0)
# The rail carriage travels this far either side of the robot origin (urdf/joint_properties.xacro,
# restocker_rail_lower/upper). Copied for the same reason: this test expands only the workcell.
# The shipped baseline mounts robot and shelf with the same x origin, so shelf x is world x.
RAIL_TRAVEL_X_M = 1.7
# The arm facts these geometry checks need, copied from the expanded planning URDF at zero and the
# UR10e datasheet: the shoulder-pan axis is 0.461 m up the world z axis (0.28 carriage top + 0.1807
# base offset) and sits on the rail line (world y 0), and the 1.30 m reach is shoulder to tool.
SHOULDER_AXIS_WORLD_Z_M = 0.461
ARM_REACH_M = 1.30
# The carriage is 0.46 m wide and rides the rail over the whole x stroke (urdf/rail.xacro): nothing
# fixed may sit inside that y band at carriage height.
CARRIAGE_HALF_WIDTH_Y_M = 0.23
# A surface target must keep this much of the reach unused for the wrist and gripper, and the pad
# must keep this much clear of the turning wrist's sweep (see the sweep test).
REACH_RESERVE_M = 0.20
TURN_SWEEP_CLEAR_RADIUS_M = 0.18


@pytest.fixture(scope="module")
def geometry() -> dict:
    return yaml.safe_load(GEOMETRY_FILE.read_text())


@pytest.fixture(scope="module")
def catalog() -> dict:
    return yaml.safe_load(CATALOG_FILE.read_text())


@pytest.fixture(scope="module")
def workcell() -> ET.Element:
    expanded = subprocess.run(
        ["xacro", str(WORKCELL_XACRO)], check=True, capture_output=True, text=True
    ).stdout
    with tempfile.NamedTemporaryFile(mode="w", suffix=".urdf") as urdf:
        urdf.write(expanded)
        urdf.flush()
        subprocess.run(["check_urdf", urdf.name], check=True, capture_output=True, text=True)
    return ET.fromstring(expanded)


def _xyz(joint: ET.Element) -> tuple[float, float, float]:
    return tuple(float(value) for value in joint.find("origin").attrib["xyz"].split())


def _vector(value: str) -> tuple[float, float, float]:
    parsed = tuple(float(component) for component in value.split())
    assert len(parsed) == 3
    return parsed


def test_workcell_is_an_independent_shelf_root(workcell: ET.Element) -> None:
    links = {link.attrib["name"] for link in workcell.findall("link")}
    child_links = {joint.find("child").attrib["link"] for joint in workcell.findall("joint")}
    assert links - child_links == {"shelf"}
    assert workcell.findtext("gazebo/static") == "true"


def test_every_configured_lane_has_its_own_frame(workcell: ET.Element, geometry: dict) -> None:
    # Placement resolves its destination lane through tf2. The link set is compared as a whole so
    # a frame without a matching lane also fails. The two fixed surfaces are links for the same
    # reason: their origins are the pad-top and rim frames the motion side names.
    links = {link.attrib["name"] for link in workcell.findall("link")}
    assert links == set(geometry["lanes"]) | {
        "shelf",
        "roller_bed",
        "inspection_station",
        "discard_box",
        "overhead_camera_link",
        "overhead_camera_optical_frame",
    }
    assert len(geometry["lanes"]) == 6


def test_lane_frames_start_at_rear_and_advance_along_positive_y(
    workcell: ET.Element, geometry: dict
) -> None:
    joints = {joint.attrib["name"]: joint for joint in workcell.findall("joint")}
    for lane_id, lane in geometry["lanes"].items():
        joint = joints[f"{lane_id}_joint"]
        assert _xyz(joint) == (lane["center_x_m"], 0.0, 0.0)
        assert joint.find("origin").attrib["rpy"] == "0 0 0"
        assert lane["frame_id"] == lane_id
        assert tuple(lane["insertion_axis"]) == (0.0, 1.0, 0.0)


def _bed_height(geometry: dict, depth: float) -> float:
    """Return the roller surface height above the shelf datum at a lane depth."""
    shelf = geometry["shelf"]
    datum = shelf["depth_m"] - shelf["front_retainer_depth_m"]
    return (datum - depth) * math.tan(math.radians(shelf["lane_incline_deg"]))


def test_roller_bed_is_a_separate_inclined_link(workcell: ET.Element, geometry: dict) -> None:
    # The bed is the only low-friction surface and URDF <gazebo reference> friction is per link,
    # so it cannot share the shelf link with the stock tray.
    bed = workcell.find("link[@name='roller_bed']")
    assert bed is not None
    joint = workcell.find("joint[@name='roller_bed_joint']")
    assert joint.find("parent").attrib["link"] == "shelf"
    assert _xyz(joint) == (0.0, 0.0, 0.0)
    assert joint.find("origin").attrib["rpy"] == "0 0 0"

    shelf_geometry = geometry["shelf"]
    incline = math.radians(shelf_geometry["lane_incline_deg"])
    collisions = {item.attrib["name"]: item for item in bed.findall("collision")}
    assert set(collisions) == {"roller_bed_collision"}
    slab = collisions["roller_bed_collision"]
    # As long as the shelf measured along the slope, and pitched nose-down toward the customer.
    assert _vector(slab.find("geometry/box").attrib["size"]) == pytest.approx(
        (
            shelf_geometry["width_m"],
            shelf_geometry["depth_m"] / math.cos(incline),
            shelf_geometry["support_thickness_m"],
        )
    )
    assert _vector(slab.find("origin").attrib["rpy"]) == pytest.approx((-incline, 0.0, 0.0))

    # The slab's top face is the surface every height in the survey is quoted against: level with
    # the lane floor at the rail face and rising behind it.
    centre = _vector(slab.find("origin").attrib["xyz"])
    half = shelf_geometry["support_thickness_m"] / 2.0
    surface_y = centre[1] + half * math.sin(incline)
    surface_z = centre[2] + half * math.cos(incline)
    assert surface_z == pytest.approx(_bed_height(geometry, surface_y))
    assert surface_y == pytest.approx(shelf_geometry["depth_m"] / 2.0)

    # The rollers are visual only, tangent to that surface, and spaced as surveyed.
    assert not bed.findall("collision[@name='roller_00_collision']")
    rollers = [
        item for item in bed.findall("visual") if item.attrib["name"] not in {"roller_bed_visual"}
    ]
    assert len(rollers) == int(shelf_geometry["depth_m"] / shelf_geometry["roller_pitch_m"])
    radius = shelf_geometry["roller_radius_m"]
    for index, roller in enumerate(rollers):
        cylinder = roller.find("geometry/cylinder")
        assert float(cylinder.attrib["radius"]) == radius
        assert float(cylinder.attrib["length"]) == shelf_geometry["width_m"]
        depth = (index + 0.5) * shelf_geometry["roller_pitch_m"]
        assert _vector(roller.find("origin").attrib["xyz"]) == pytest.approx(
            (
                0.0,
                depth - radius * math.sin(incline),
                _bed_height(geometry, depth) - radius * math.cos(incline),
            )
        )


def test_shelf_and_stock_tray_collision_envelopes(workcell: ET.Element, geometry: dict) -> None:
    shelf = workcell.find("link[@name='shelf']")
    collisions = {item.attrib["name"]: item for item in shelf.findall("collision")}
    shelf_geometry = geometry["shelf"]
    stock_geometry = geometry["stock_tray"]
    stock_tray = collisions["stock_tray_collision"]
    assert _vector(stock_tray.find("geometry/box").attrib["size"]) == (
        stock_geometry["width_m"],
        stock_geometry["depth_m"],
        stock_geometry["thickness_m"],
    )
    assert _vector(stock_tray.find("origin").attrib["xyz"]) == tuple(
        stock_geometry["center_xyz_m"]
    )
    assert {name for name in collisions if name.endswith("_collision")} == {
        f"{name}_collision" for name in shelf_geometry["divider_x_m"]
    } | {
        "front_retainer_collision",
        "stock_tray_collision",
    }


def _collision_boxes(
    workcell: ET.Element, link_name: str, joint_name: str | None = None
) -> dict[str, tuple[tuple[float, float, float], tuple[float, float, float]]]:
    """Return each named collision of a link as (centre, bounding size) in the shelf frame."""
    link = workcell.find(f"link[@name='{link_name}']")
    assert link is not None, f"no link {link_name}"
    offset = _xyz(workcell.find(f"joint[@name='{joint_name}']")) if joint_name else (0.0, 0.0, 0.0)
    boxes = {}
    for collision in link.findall("collision"):
        centre = _vector(collision.find("origin").attrib["xyz"])
        box = collision.find("geometry/box")
        cylinder = collision.find("geometry/cylinder")
        if box is not None:
            size = _vector(box.attrib["size"])
        elif cylinder is not None:
            diameter = 2.0 * float(cylinder.attrib["radius"])
            size = (diameter, diameter, float(cylinder.attrib["length"]))
        else:
            raise AssertionError(
                f"collision {collision.attrib['name']} is not a box or a cylinder"
            )
        boxes[collision.attrib["name"]] = (
            tuple(centre[axis] + offset[axis] for axis in range(3)),
            size,
        )
    return boxes


def _aabb(
    centre: tuple[float, float, float], size: tuple[float, float, float]
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    return (
        tuple(centre[axis] - size[axis] / 2.0 for axis in range(3)),
        tuple(centre[axis] + size[axis] / 2.0 for axis in range(3)),
    )


def _intersects(
    left: tuple[tuple[float, ...], tuple[float, ...]],
    right: tuple[tuple[float, ...], tuple[float, ...]],
    tolerance: float = 1.0e-9,
) -> bool:
    """Return whether two AABBs share any interior volume; touching faces do not."""
    return all(
        left[0][axis] < right[1][axis] - tolerance and right[0][axis] < left[1][axis] - tolerance
        for axis in range(3)
    )


def test_inspection_station_is_a_pad_level_with_the_shelf_datum(
    workcell: ET.Element, geometry: dict
) -> None:
    station = geometry["inspection_station"]
    pad_center = station["pad_center_xyz_m"]
    pad_size = station["pad_size_xyz_m"]
    pedestal_size = station["pedestal_size_xyz_m"]
    joint = workcell.find("joint[@name='inspection_station_joint']")
    # The link origin is the pad-top centre, the frame the motion side names, as a lane frame is.
    assert joint.find("parent").attrib["link"] == "shelf"
    assert _xyz(joint) == tuple(pad_center)
    assert joint.find("origin").attrib["rpy"] == "0 0 0"

    boxes = _collision_boxes(workcell, "inspection_station", "inspection_station_joint")
    assert set(boxes) == {"pad_collision", "pedestal_collision"}
    assert boxes["pad_collision"][1] == pytest.approx(tuple(pad_size))
    assert boxes["pedestal_collision"][1] == pytest.approx(tuple(pedestal_size))
    pad = _aabb(*boxes["pad_collision"])
    pedestal = _aabb(*boxes["pedestal_collision"])
    # The pad is a disc whose bounding size is the surveyed pad_size_xyz_m, so every consumer that
    # reads the yaml (the executor's station envelope, the perception support surface) keeps the
    # same numbers while the corners the turning wrist clipped are gone.
    pad_cylinder = workcell.find(
        "link[@name='inspection_station']/collision[@name='pad_collision']/geometry/cylinder"
    )
    assert pad_cylinder is not None
    assert float(pad_cylinder.attrib["radius"]) == pytest.approx(pad_size[0] / 2.0)
    assert float(pad_cylinder.attrib["length"]) == pytest.approx(pad_size[2])
    assert (
        workcell.find(
            "link[@name='inspection_station']/collision[@name='pedestal_collision']/geometry/box"
        )
        is not None
    )
    # The pad top is the surveyed surface, level with the shelf datum where every lane starts, and
    # 0.75 m up in the world: high enough that a product on it is seen at the confirm eye height.
    assert pad[1][2] == pytest.approx(pad_center[2])
    assert pad[1][2] == pytest.approx(0.0)
    assert pad[0][2] == pytest.approx(pad_center[2] - pad_size[2])
    assert WORKCELL_POSE[2] + pad[1][2] == pytest.approx(0.75)
    # The pedestal sits directly under the pad and reaches the world floor, so it is the pedestal
    # height that sets the pad level: a scenario that raises the cell must raise it too.
    assert pedestal[1][2] == pytest.approx(pad[0][2])
    assert pedestal[0][2] == pytest.approx(pad_center[2] - pad_size[2] - pedestal_size[2])
    assert WORKCELL_POSE[2] + pedestal[0][2] == pytest.approx(0.0)
    # The surveyed station frame in the world: pad top centre.
    pad_top_world = tuple(WORKCELL_POSE[axis] + pad_center[axis] for axis in range(3))
    assert pad_top_world == pytest.approx((-1.10, -0.80, 0.75))


def test_station_stays_inside_the_rail_stroke_and_clear_of_the_stock_tray(
    workcell: ET.Element, geometry: dict
) -> None:
    # The arm can only work where the rail can take it, and a product on the pad must never read as
    # occupancy of the tray, so the station has to be inside the stroke and outside the volume.
    boxes = _collision_boxes(workcell, "inspection_station", "inspection_station_joint")
    volume = geometry["stock_tray"]["usable_volume"]
    tray = _aabb(tuple(volume["center_xyz_m"]), tuple(volume["size_xyz_m"]))
    for name, box in boxes.items():
        aabb = _aabb(*box)
        assert aabb[0][0] >= -RAIL_TRAVEL_X_M
        assert aabb[1][0] <= RAIL_TRAVEL_X_M
        assert not _intersects(aabb, tray), f"{name} intrudes into the stock tray volume"
        assert aabb[1][0] < tray[0][0]
    # The surveyed margin from the pad's right edge to the tray's usable volume, and from the pad's
    # nearest y to the shelf front: the two clearances the reach and occlusion notes rest on.
    pad = _aabb(*boxes["pad_collision"])
    assert tray[0][0] - pad[1][0] == pytest.approx(0.27)
    assert -pad[1][1] == pytest.approx(1.20)


def test_station_footprint_stays_inside_the_turn_sweep(
    workcell: ET.Element, geometry: dict
) -> None:
    """A full turn orbits the wrist about the pad axis; the pad must never reach into it."""
    # The turn rotates the held product about the pad-top centre, so wrist_1_link and forearm_link
    # orbit that axis at a fixed radius. Reconstructed from the pilot's refused 15 deg leg (rail
    # -1.3987857, pan 2.151031792, lift -1.714524921, elbow -1.971311770, wrist_1 0.544244037),
    # with the UR10e collision meshes: wrist_1 comes no nearer than 0.18 m to that axis over
    # z 0.714..0.838, the pad's own band. A square pad's corners (0.212 m for 0.30, 0.184 m for
    # 0.26) sit inside it, which is why the same corner clipped on some rail branches and not
    # others. The disc keeps the whole footprint inside TURN_SWEEP_CLEAR_RADIUS_M at every azimuth.
    station = geometry["inspection_station"]
    pad_cylinder = workcell.find(
        "link[@name='inspection_station']/collision[@name='pad_collision']/geometry/cylinder"
    )
    assert pad_cylinder is not None
    radius = float(pad_cylinder.attrib["radius"])
    assert radius <= TURN_SWEEP_CLEAR_RADIUS_M
    # The pedestal is below the pad but its corners must clear the same sweep if a branch dips to
    # its top plane.
    pedestal = station["pedestal_size_xyz_m"]
    pedestal_corner = math.hypot(pedestal[0], pedestal[1]) / 2.0
    assert pedestal_corner <= TURN_SWEEP_CLEAR_RADIUS_M
    # Both keep a real margin, not a millimetre.
    assert TURN_SWEEP_CLEAR_RADIUS_M - radius >= 0.02
    assert TURN_SWEEP_CLEAR_RADIUS_M - pedestal_corner >= 0.02


def test_discard_box_is_an_open_top_receptacle(workcell: ET.Element, geometry: dict) -> None:
    box_geometry = geometry["discard_box"]
    outer = box_geometry["outer_size_xyz_m"]
    wall = box_geometry["wall_thickness_m"]
    inner_depth = box_geometry["inner_depth_m"]
    joint = workcell.find("joint[@name='discard_box_joint']")
    assert joint.find("parent").attrib["link"] == "shelf"
    # The link origin is the rim centre, the frame the release pose is measured against.
    assert _xyz(joint) == tuple(box_geometry["rim_center_xyz_m"])
    assert joint.find("origin").attrib["rpy"] == "0 0 0"

    boxes = _collision_boxes(workcell, "discard_box", "discard_box_joint")
    assert set(boxes) == {
        "floor_collision",
        "wall_x_min_collision",
        "wall_x_max_collision",
        "wall_y_min_collision",
        "wall_y_max_collision",
    }
    # Measured in the link frame, whose origin is the rim centre.
    rim = _vector(joint.find("origin").attrib["xyz"])
    aabbs = {
        name: _aabb(tuple(box[0][axis] - rim[axis] for axis in range(3)), box[1])
        for name, box in boxes.items()
    }
    # The five boxes make the surveyed outer shell exactly: rim at the frame, bottom one outer
    # height below it.
    envelope = (
        tuple(min(aabb[0][axis] for aabb in aabbs.values()) for axis in range(3)),
        tuple(max(aabb[1][axis] for aabb in aabbs.values()) for axis in range(3)),
    )
    assert envelope[0] == pytest.approx((-outer[0] / 2.0, -outer[1] / 2.0, -outer[2]))
    assert envelope[1] == pytest.approx((outer[0] / 2.0, outer[1] / 2.0, 0.0))
    # Open top: no collision rises above the rim ...
    assert max(aabb[1][2] for aabb in aabbs.values()) == pytest.approx(0.0)
    # ... and the surveyed inner cavity is empty, so a product can only enter from above.
    cavity = _aabb(
        (0.0, 0.0, -inner_depth / 2.0),
        (outer[0] - 2.0 * wall, outer[1] - 2.0 * wall, inner_depth),
    )
    assert cavity[0][2] == pytest.approx(-inner_depth)
    assert cavity[1][2] == pytest.approx(0.0)
    for name, aabb in aabbs.items():
        assert not _intersects(aabb, cavity), f"{name} intrudes into the box cavity"
    # The surveyed rim frame in the world.
    rim_world = tuple(
        WORKCELL_POSE[axis] + box_geometry["rim_center_xyz_m"][axis] for axis in range(3)
    )
    assert rim_world == pytest.approx((-1.48, -0.80, 0.18))


def test_discard_box_is_outside_the_stock_tray_and_the_shelf(
    workcell: ET.Element, geometry: dict
) -> None:
    # The box is on the far side of the station from the tray approach: a product carried to it
    # never crosses the tray, and the box never becomes part of the shelf's obstacle envelope.
    boxes = _collision_boxes(workcell, "discard_box", "discard_box_joint")
    volume = geometry["stock_tray"]["usable_volume"]
    tray = _aabb(tuple(volume["center_xyz_m"]), tuple(volume["size_xyz_m"]))
    shelf_min = [math.inf] * 3
    shelf_max = [-math.inf] * 3
    for link_name, joint_name in (("shelf", None), ("roller_bed", "roller_bed_joint")):
        for box in _collision_boxes(workcell, link_name, joint_name).values():
            aabb = _aabb(*box)
            shelf_min = [min(shelf_min[axis], aabb[0][axis]) for axis in range(3)]
            shelf_max = [max(shelf_max[axis], aabb[1][axis]) for axis in range(3)]
    shelf = (tuple(shelf_min), tuple(shelf_max))
    for name, box in boxes.items():
        aabb = _aabb(*box)
        assert not _intersects(aabb, tray), f"{name} reaches the tray usable volume"
        assert not _intersects(aabb, shelf), f"{name} reaches the shelf"
        assert aabb[1][0] < tray[0][0]
        assert aabb[1][0] < shelf[0][0]
    # The surveyed margins: 0.62 m from the tray's usable volume, 0.05 m from the station pad.
    # The pad margin is smaller than before on purpose: the box moved 0.14 m toward the pad so the
    # held carry is one 0.38 m straight leg instead of a 0.52 m reach across the station.
    station = _collision_boxes(workcell, "inspection_station", "inspection_station_joint")
    pad = _aabb(*station["pad_collision"])
    box_right = max(_aabb(*box)[1][0] for box in boxes.values())
    assert tray[0][0] - box_right == pytest.approx(0.62)
    assert pad[0][0] - box_right == pytest.approx(0.05)
    # Neither station collision may reach the box: the pedestal is only 0.12 m away, the pad 0.05.
    box_envelope = (
        tuple(min(_aabb(*box)[0][axis] for box in boxes.values()) for axis in range(3)),
        tuple(max(_aabb(*box)[1][axis] for box in boxes.values()) for axis in range(3)),
    )
    for name, station_box in station.items():
        assert not _intersects(_aabb(*station_box), box_envelope), name
    # The carriage sweeps the whole x stroke at world y +/-0.23 and z 0.16..0.28, which the box's
    # top 0.02 m shares, so its near face must stay out of that band with real margin.
    box_near_y = max(_aabb(*box)[1][1] for box in boxes.values())
    assert box_near_y <= -CARRIAGE_HALF_WIDTH_Y_M - 0.10


def test_discard_place_is_one_short_carry_from_the_pad(
    workcell: ET.Element, geometry: dict
) -> None:
    """The pick and the discard release must fit one IK branch: same y, one short lateral move."""
    station = geometry["inspection_station"]["pad_center_xyz_m"]
    rim = geometry["discard_box"]["rim_center_xyz_m"]
    pad_top_world = tuple(WORKCELL_POSE[axis] + station[axis] for axis in range(3))
    rim_world = tuple(WORKCELL_POSE[axis] + rim[axis] for axis in range(3))
    # Each surface must be reachable with the rail parked over it, keeping REACH_RESERVE_M unused
    # for the wrist and the gripper. Both are 0.80 m out from the rail line in y and within 0.30 m
    # of the shoulder axis in z, so both sit in the proven tray front-row posture, not at the edge
    # of the arm's 1.30 m reach.
    for name, point in (("pad", pad_top_world), ("box", rim_world)):
        reach = math.hypot(point[1], point[2] - SHOULDER_AXIS_WORLD_Z_M)
        assert reach + REACH_RESERVE_M <= ARM_REACH_M, name
        assert point[0] >= -RAIL_TRAVEL_X_M
        assert point[0] <= RAIL_TRAVEL_X_M
    # The box sits on the pad's -x axis, so the held carry from the pad is one straight lateral
    # move of 0.38 m - the leg the pilot's pre-grasp chain could not prove at 0.52 m - plus the
    # 0.57 m drop that the discard surface already descends through.
    assert rim_world[1] == pytest.approx(pad_top_world[1])
    carry = math.hypot(pad_top_world[0] - rim_world[0], pad_top_world[1] - rim_world[1])
    assert carry == pytest.approx(0.38)
    assert carry <= 0.40
    assert pad_top_world[2] - rim_world[2] == pytest.approx(0.57)


def test_discard_cavity_holds_every_catalogued_product(geometry: dict, catalog: dict) -> None:
    """The box must accept any product it may have to scrap, toppled, with wall clearance."""
    box_geometry = geometry["discard_box"]
    outer = box_geometry["outer_size_xyz_m"]
    wall = box_geometry["wall_thickness_m"]
    inner_half = outer[0] / 2.0 - wall
    inner_depth = box_geometry["inner_depth_m"]
    assert outer[1] / 2.0 - wall == pytest.approx(inner_half)
    # The action's surface_edge_margin_m keeps this much clear of the wall around the target spot.
    margin = 0.01
    for item in catalog["geometries"]:
        shape = item["shape"]
        key = item["geometry_key"]
        if shape["type"] == "box":
            size = shape["size_xyz_m"]
            extents = sorted(size, reverse=True)
            footprint_radius = math.hypot(size[0], size[1]) / 2.0
        else:
            extents = sorted(
                (shape["height_m"], 2.0 * shape["radius_m"], 2.0 * shape["radius_m"]),
                reverse=True,
            )
            footprint_radius = shape["radius_m"]
        assert footprint_radius + margin <= inner_half, key
        # A toppled product still has to fit inside the cavity and under its open top.
        assert extents[0] <= 2.0 * inner_half, key
        assert extents[1] <= inner_depth, key


def test_lane_and_stock_volumes_fit_surveyed_collision_boundaries(
    workcell: ET.Element, geometry: dict, catalog: dict
) -> None:
    shelf = workcell.find("link[@name='shelf']")
    collisions = {item.attrib["name"]: item for item in shelf.findall("collision")}
    shelf_geometry = geometry["shelf"]
    # Sorted by position so out-of-order divider entries are measured against the lane they bound.
    divider_centers = sorted(
        _vector(collisions[f"{name}_collision"].find("origin").attrib["xyz"])[0]
        for name in shelf_geometry["divider_x_m"]
    )
    assert len(divider_centers) == len(geometry["lanes"]) + 1
    divider_half_width = shelf_geometry["divider_thickness_m"] / 2.0
    # On a gravity lane the rail face lies inside the usable volume: products rest leaning on it,
    # and a volume stopping short of it would report completed placements as obstructions.
    rail_face_depth = shelf_geometry["depth_m"] - shelf_geometry["front_retainer_depth_m"]
    incline = math.tan(math.radians(shelf_geometry["lane_incline_deg"]))
    # How far past the rail face the tallest product leans: it touches the rail at the rail's top
    # edge and everything above that overhangs it.
    tallest = max(
        item["shape"]["size_xyz_m"][2]
        if item["shape"]["type"] == "box"
        else item["shape"]["height_m"]
        for item in catalog["geometries"]
    )
    assert tallest > shelf_geometry["front_retainer_height_m"]
    lean = (tallest - shelf_geometry["front_retainer_height_m"]) * incline
    assert divider_centers[0] == pytest.approx(-shelf_geometry["width_m"] / 2.0)
    assert divider_centers[-1] == pytest.approx(shelf_geometry["width_m"] / 2.0)

    for index, (lane_id, lane) in enumerate(sorted(geometry["lanes"].items())):
        left_inner = divider_centers[index] + divider_half_width
        right_inner = divider_centers[index + 1] - divider_half_width
        assert lane["center_x_m"] == pytest.approx((left_inner + right_inner) / 2.0)
        assert lane["usable_width_m"] + 2.0 * lane["side_clearance_m"] <= (
            right_inner - left_inner + 1.0e-12
        )
        lane_front = lane["rear_clearance_m"] + lane["usable_depth_m"]
        # The volume stops inside the shelf, with its surveyed margin to the front edge.
        assert lane_front + lane["front_clearance_m"] <= (shelf_geometry["depth_m"] + 1.0e-12)
        # It also reaches far enough past the rail face to hold a product leaning on the rail.
        assert rail_face_depth < lane_front
        assert rail_face_depth + lean <= lane_front + 1.0e-12
        # The ceiling clears the bed's rear lip plus the tallest product, where the arm sets it
        # down.
        assert lane["floor_clearance_m"] + lane["usable_height_m"] <= (
            shelf_geometry["divider_height_m"] + 1.0e-12
        )
        assert _bed_height(geometry, 0.0) + tallest <= (
            lane["floor_clearance_m"] + lane["usable_height_m"] + 1.0e-12
        )
        # Release depth is rear clearance + product radius + entry clearance, so it is checked per
        # catalogued product: each must be contained when released and released behind the rail
        # face so the bed carries it forward.
        for item in catalog["geometries"]:
            if item["shape"]["type"] == "box":
                continue  # no lane placement model for a box yet (CMB-119 stage 1)
            release = (
                lane["rear_clearance_m"]
                + item["shape"]["radius_m"]
                + lane["insert_entry_clearance_m"]
            )
            assert release - item["shape"]["radius_m"] >= lane["rear_clearance_m"]
            assert release < rail_face_depth
        assert lane["frame_id"] == lane_id

    stock = geometry["stock_tray"]
    volume = stock["usable_volume"]
    assert volume["size_xyz_m"][0] <= stock["width_m"]
    assert volume["size_xyz_m"][1] <= stock["depth_m"]
    tray_top = stock["center_xyz_m"][2] + stock["thickness_m"] / 2.0
    volume_floor = volume["center_xyz_m"][2] - volume["size_xyz_m"][2] / 2.0
    assert volume_floor == pytest.approx(tray_top)


def test_versioned_geometry_file_is_the_actual_xacro_input(geometry: dict) -> None:
    assert geometry["schema_version"] == 1
    modified = yaml.safe_load(GEOMETRY_FILE.read_text())
    modified["shelf"]["width_m"] = 2.6
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as config:
        yaml.safe_dump(modified, config)
        config.flush()
        expanded = subprocess.run(
            ["xacro", str(WORKCELL_XACRO), f"geometry_config:={config.name}"],
            check=True,
            capture_output=True,
            text=True,
        ).stdout
    workcell = ET.fromstring(expanded)
    slab = workcell.find("link[@name='roller_bed']/collision[@name='roller_bed_collision']")
    assert _vector(slab.find("geometry/box").attrib["size"])[0] == 2.6


def test_overhead_camera_uses_ros_optical_axes(workcell: ET.Element) -> None:
    joint = workcell.find("joint[@name='overhead_camera_optical_joint']")
    roll, pitch, yaw = (float(value) for value in joint.find("origin").attrib["rpy"].split())
    assert roll == pytest.approx(-math.pi / 2.0)
    assert pitch == 0.0
    assert yaw == pytest.approx(-math.pi / 2.0)


def _rotation(roll: float, pitch: float, yaw: float) -> list[list[float]]:
    """Return the URDF rpy rotation Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _joint_pose(joint: ET.Element) -> tuple[list[list[float]], tuple[float, float, float]]:
    origin = joint.find("origin")
    return (
        _rotation(*(float(value) for value in origin.attrib["rpy"].split())),
        tuple(float(value) for value in origin.attrib["xyz"].split()),
    )


def _shelf_from_optical(workcell: ET.Element) -> tuple[list[list[float]], tuple[float, ...]]:
    """Compose shelf -> overhead_camera_link -> overhead_camera_optical_frame."""
    mount_rotation, mount_translation = _joint_pose(
        workcell.find("joint[@name='overhead_camera_mount_joint']")
    )
    optical_rotation, optical_translation = _joint_pose(
        workcell.find("joint[@name='overhead_camera_optical_joint']")
    )
    rotation = [
        [sum(mount_rotation[i][k] * optical_rotation[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]
    translation = tuple(
        mount_translation[i] + sum(mount_rotation[i][k] * optical_translation[k] for k in range(3))
        for i in range(3)
    )
    return rotation, translation


def _overhead_sensor(workcell: ET.Element) -> ET.Element:
    return workcell.find("gazebo[@reference='overhead_camera_link']/sensor")


def test_overhead_camera_publishes_in_its_optical_frame(workcell: ET.Element) -> None:
    # Gazebo would otherwise stamp images with the sensor's scoped name, which is not a TF frame.
    sensor = _overhead_sensor(workcell)
    assert sensor is not None
    assert sensor.attrib["type"] == "rgbd_camera"
    assert sensor.findtext("gz_frame_id") == "overhead_camera_optical_frame"
    assert sensor.findtext("topic") == "overhead_camera"
    assert float(sensor.findtext("update_rate")) > 0.0
    # The sensor renders from the link origin, which is the optical frame, so they cannot drift.
    assert sensor.find("pose") is None
    assert _joint_pose(workcell.find("joint[@name='overhead_camera_optical_joint']"))[1] == (
        0.0,
        0.0,
        0.0,
    )


def test_overhead_camera_frustum_contains_every_surveyed_work_region(
    workcell: ET.Element, geometry: dict
) -> None:
    """Every volume the robot works in must be inside the detection camera's image."""
    # Placement and FOV go together. Both work regions are surveyed in the shelf frame, which the
    # camera hangs off, so no simulator or scenario pose is needed.
    sensor = _overhead_sensor(workcell)
    camera = sensor.find("camera")
    width = int(camera.findtext("image/width"))
    height = int(camera.findtext("image/height"))
    focal_length = (width / 2.0) / math.tan(float(camera.findtext("horizontal_fov")) / 2.0)
    near = float(camera.findtext("clip/near"))
    far = float(camera.findtext("clip/far"))
    rotation, translation = _shelf_from_optical(workcell)

    def project(point: tuple[float, float, float]) -> tuple[float, float, float]:
        offset = [point[i] - translation[i] for i in range(3)]
        # The rotation is shelf <- optical, so its transpose maps a shelf point into the camera.
        camera_point = [sum(rotation[k][i] * offset[k] for k in range(3)) for i in range(3)]
        assert camera_point[2] > 0.0, f"{point} is behind the camera"
        return (
            focal_length * camera_point[0] / camera_point[2] + width / 2.0,
            focal_length * camera_point[1] / camera_point[2] + height / 2.0,
            camera_point[2],
        )

    regions = {}
    volume = geometry["stock_tray"]["usable_volume"]
    centre, size = volume["center_xyz_m"], volume["size_xyz_m"]
    regions["stock_tray"] = [
        (
            centre[0] + sx * size[0] / 2.0,
            centre[1] + sy * size[1] / 2.0,
            centre[2] + sz * size[2] / 2.0,
        )
        for sx in (-1, 1)
        for sy in (-1, 1)
        for sz in (-1, 1)
    ]
    for lane_id, lane in geometry["lanes"].items():
        half_width = lane["usable_width_m"] / 2.0
        regions[lane_id] = [
            (lane["center_x_m"] + sx * half_width, y, z)
            for sx in (-1, 1)
            for y in (
                lane["rear_clearance_m"],
                lane["rear_clearance_m"] + lane["usable_depth_m"],
            )
            for z in (
                lane["floor_clearance_m"],
                lane["floor_clearance_m"] + lane["usable_height_m"],
            )
        ]

    for name, corners in regions.items():
        for corner in corners:
            u, v, depth = project(corner)
            assert 0.0 <= u <= width, f"{name} corner {corner} projects to u={u:.1f}"
            assert 0.0 <= v <= height, f"{name} corner {corner} projects to v={v:.1f}"
            assert near < depth < far, f"{name} corner {corner} is {depth:.2f} m away"


def test_prefix_applies_to_every_workcell_link_and_joint() -> None:
    expanded = subprocess.run(
        ["xacro", str(WORKCELL_XACRO), "prefix:=test_"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    workcell = ET.fromstring(expanded)
    assert all(link.attrib["name"].startswith("test_") for link in workcell.findall("link"))
    assert all(joint.attrib["name"].startswith("test_") for joint in workcell.findall("joint"))
