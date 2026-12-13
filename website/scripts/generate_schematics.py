#!/usr/bin/env python3
# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
# SPDX-License-Identifier: MIT
"""Generate educational 2D schematics from surveyed workcell / robot geometry.

Reads metres from:
  restocker_description/config/workcell_geometry.yaml
  restocker_description/config/gripper_geometry.yaml
  restocker_description/config/product_collision_catalog.yaml
  restocker_gazebo/config/baseline_products.yaml (workcell_pose)
  restocker_description/urdf/{rail,arm,sensors,workcell}.xacro (link sizes / mounts)

Writes SVG files under website/static/img/schematics/. Does not invent dimensions.
"""

from __future__ import annotations

import argparse
from collections.abc import Iterable
import math
from pathlib import Path
import re
from xml.sax.saxutils import escape

import yaml

# Site primary teal from website/src/css/custom.css
TEAL = "#1f6b5c"
TEAL_SOFT = "#d7ebe6"
INK = "#1a1f24"
MUTED = "#5a6570"
LINE = "#2c3640"
FILL_RAIL = "#e8eaed"
FILL_ARM = "#f4f6f8"
FILL_SHELF = "#eef2f4"
FILL_TRAY = "#dfe5ea"
FILL_RETAINER = "#2d343c"
FILL_PRODUCT = "#c5ddd7"
ACCENT = TEAL


def repo_root_from_script(script: Path) -> Path:
    # website/scripts/this.py -> repo root
    return script.resolve().parents[2]


def load_yaml(path: Path) -> dict:
    with path.open(encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def parse_first_box(xacro: str, link_fragment: str) -> tuple[float, float, float]:
    """Return the first <box size="x y z"/> under a link whose name contains link_fragment."""
    link_re = re.compile(
        rf'<link name="[^"]*{re.escape(link_fragment)}[^"]*">(?P<body>.*?)</link>',
        re.DOTALL,
    )
    match = link_re.search(xacro)
    if not match:
        raise RuntimeError(f"link containing {link_fragment!r} not found")
    box = re.search(
        r'<box size="([0-9.eE+-]+) ([0-9.eE+-]+) ([0-9.eE+-]+)"/>', match.group("body")
    )
    if not box:
        raise RuntimeError(f"box geometry missing for {link_fragment}")
    return tuple(float(v) for v in box.groups())  # type: ignore[return-value]


def parse_first_cylinder(xacro: str, link_fragment: str) -> tuple[float, float]:
    link_re = re.compile(
        rf'<link name="[^"]*{re.escape(link_fragment)}[^"]*">(?P<body>.*?)</link>',
        re.DOTALL,
    )
    match = link_re.search(xacro)
    if not match:
        raise RuntimeError(f"link containing {link_fragment!r} not found")
    cyl = re.search(
        r'<cylinder radius="([0-9.eE+-]+)" length="([0-9.eE+-]+)"/>', match.group("body")
    )
    if not cyl:
        raise RuntimeError(f"cylinder geometry missing for {link_fragment}")
    return float(cyl.group(1)), float(cyl.group(2))


def parse_joint_origin_z(xacro: str, joint_fragment: str) -> float:
    joint_re = re.compile(
        rf'<joint name="[^"]*{re.escape(joint_fragment)}[^"]*"[^>]*>\s*'
        rf'(?:.*?)<origin xyz="([0-9.eE+-]+) ([0-9.eE+-]+) ([0-9.eE+-]+)"',
        re.DOTALL,
    )
    match = joint_re.search(xacro)
    if not match:
        raise RuntimeError(f"joint origin for {joint_fragment!r} not found")
    return float(match.group(3))


def parse_overhead_camera_xyz(workcell_xacro: str) -> tuple[float, float, float]:
    match = re.search(
        r'overhead_camera_mount_joint.*?<origin xyz="([0-9.eE+-]+) ([0-9.eE+-]+) ([0-9.eE+-]+)"',
        workcell_xacro,
        re.DOTALL,
    )
    if not match:
        raise RuntimeError("overhead camera mount origin not found")
    return tuple(float(v) for v in match.groups())  # type: ignore[return-value]


def parse_wrist_camera_xyz(sensors_xacro: str) -> tuple[float, float, float]:
    match = re.search(
        r'wrist_camera_mount_joint.*?<origin xyz="([0-9.eE+-]+) ([0-9.eE+-]+) ([0-9.eE+-]+)"',
        sensors_xacro,
        re.DOTALL,
    )
    if not match:
        raise RuntimeError("wrist camera mount origin not found")
    return tuple(float(v) for v in match.groups())  # type: ignore[return-value]


class Svg:
    def __init__(self, width: float, height: float, title: str) -> None:
        self.width = width
        self.height = height
        self.title = title
        self.parts: list[str] = []

    def add(self, fragment: str) -> None:
        self.parts.append(fragment)

    def rect(
        self,
        x: float,
        y: float,
        w: float,
        h: float,
        *,
        fill: str = "none",
        stroke: str = LINE,
        sw: float = 1.6,
        rx: float = 0,
        opacity: float = 1.0,
        dash: str | None = None,
    ) -> None:
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(
            f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
            f'rx="{rx:.2f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" '
            f'opacity="{opacity}"{dash_attr}/>'
        )

    def line(
        self,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
        *,
        stroke: str = LINE,
        sw: float = 1.6,
        dash: str | None = None,
    ) -> None:
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(
            f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" '
            f'stroke="{stroke}" stroke-width="{sw}"{dash_attr}/>'
        )

    def circle(
        self,
        cx: float,
        cy: float,
        r: float,
        *,
        fill: str = ACCENT,
        stroke: str = LINE,
        sw: float = 1.2,
    ) -> None:
        self.add(
            f'<circle cx="{cx:.2f}" cy="{cy:.2f}" r="{r:.2f}" fill="{fill}" '
            f'stroke="{stroke}" stroke-width="{sw}"/>'
        )

    def poly(
        self,
        points: Iterable[tuple[float, float]],
        *,
        fill: str = "none",
        stroke: str = LINE,
        sw: float = 1.6,
    ) -> None:
        pts = " ".join(f"{x:.2f},{y:.2f}" for x, y in points)
        self.add(f'<polygon points="{pts}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')

    def text(
        self,
        x: float,
        y: float,
        content: str,
        *,
        size: float = 13,
        fill: str = INK,
        weight: str = "600",
        anchor: str = "start",
        family: str = "IBM Plex Sans, Segoe UI, sans-serif",
    ) -> None:
        self.add(
            f'<text x="{x:.2f}" y="{y:.2f}" fill="{fill}" font-size="{size}" '
            f'font-weight="{weight}" text-anchor="{anchor}" font-family="{family}">'
            f"{escape(content)}</text>"
        )

    def label(
        self,
        x: float,
        y: float,
        name: str,
        *,
        dx: float = 10,
        dy: float = -8,
        size: float = 12,
    ) -> None:
        self.circle(x, y, 3.5, fill=ACCENT, stroke=TEAL, sw=1)
        self.line(x, y, x + dx, y + dy, stroke=ACCENT, sw=1.2)
        self.text(x + dx + 4, y + dy + 4, name, size=size, fill=TEAL, weight="700")

    def arrow(
        self,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
        *,
        stroke: str = LINE,
        sw: float = 1.6,
        dash: str | None = None,
    ) -> None:
        """A line with an arrow head at (x2, y2)."""
        self.line(x1, y1, x2, y2, stroke=stroke, sw=sw, dash=dash)
        angle = math.atan2(y2 - y1, x2 - x1)
        head = 8.0
        left = (x2 - head * math.cos(angle - 0.4), y2 - head * math.sin(angle - 0.4))
        right = (x2 - head * math.cos(angle + 0.4), y2 - head * math.sin(angle + 0.4))
        self.poly([(x2, y2), left, right], fill=stroke, stroke=stroke, sw=1)

    def box(
        self,
        x: float,
        y: float,
        w: float,
        h: float,
        lines: list[str],
        *,
        fill: str = FILL_ARM,
        stroke: str = LINE,
        dash: str | None = None,
    ) -> None:
        """A rounded box with a bold first line and plain lines under it."""
        self.rect(x, y, w, h, fill=fill, stroke=stroke, sw=1.6, rx=6, dash=dash)
        self.text(x + w / 2, y + 20, lines[0], size=12.5, anchor="middle")
        for index, line in enumerate(lines[1:]):
            self.text(
                x + w / 2,
                y + 38 + 15 * index,
                line,
                size=11,
                fill=MUTED,
                weight="500",
                anchor="middle",
            )

    def caption(self, text: str, y: float = 22) -> None:
        self.text(24, y, text, size=16, fill=INK, weight="700")

    def note(self, text: str, x: float, y: float, *, size: float = 11) -> None:
        self.text(x, y, text, size=size, fill=MUTED, weight="500")

    def render(self) -> str:
        body = "\n  ".join(self.parts)
        return (
            f'<?xml version="1.0" encoding="UTF-8"?>\n'
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.width:.0f}" '
            f'height="{self.height:.0f}" viewBox="0 0 {self.width:.0f} {self.height:.0f}" '
            f'role="img" aria-labelledby="title">\n'
            f'  <title id="title">{escape(self.title)}</title>\n'
            f'  <rect width="100%" height="100%" fill="#fbfcfd"/>\n'
            f"  {body}\n"
            f"</svg>\n"
        )


def write_svg(path: Path, svg: Svg) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(svg.render(), encoding="utf-8")
    print(f"wrote {path}")


def robot_side_and_front(geom: dict, gripper: dict, urdf_dir: Path, out: Path) -> None:
    rail = (urdf_dir / "rail.xacro").read_text(encoding="utf-8")
    rail_box = parse_first_box(rail, "rail_base")
    carriage_box = parse_first_box(rail, "carriage")
    z_rail_joint = parse_joint_origin_z(rail, "rail_joint")
    # UR10e nominal geometry from ur_description 3.5.1 default_kinematics.yaml.
    mount_height = 0.12
    shoulder_height = 0.1807
    upper_length = 0.6127
    forearm_length = 0.57155
    z_carriage = z_rail_joint
    z_base = z_carriage + mount_height
    z_shoulder = z_base + shoulder_height
    grasp = gripper["grasp_center"]["xyz_m"]
    body = gripper["body"]["size_xyz_m"]
    finger = gripper["finger"]["size_xyz_m"]

    s = 170.0
    svg = Svg(980, 560, "Robot orthographic schematic")
    svg.caption("Rail-mounted Universal Robots UR10e")
    svg.note(
        "UR10e dimensions from ur_description 3.5.1; rail and gripper dimensions remain "
        "project-owned.",
        24,
        42,
    )

    # Side view: a bent pose keeps the two UR link spans legible.
    ox, oy = 70.0, 490.0

    def sy(y_m: float) -> float:
        return ox + y_m * s

    def sz(z_m: float) -> float:
        return oy - z_m * s

    svg.text(ox - 20, 72, "Side (YZ)", size=14, fill=MUTED)
    rail_y, rail_z = rail_box[1], rail_box[2]
    svg.rect(sy(-rail_y / 2), sz(rail_z), rail_y * s, rail_z * s, fill=FILL_RAIL)
    svg.rect(
        sy(-carriage_box[1] / 2),
        sz(z_carriage + carriage_box[2]),
        carriage_box[1] * s,
        carriage_box[2] * s,
        fill=TEAL_SOFT,
        stroke=TEAL,
    )
    svg.rect(sy(-0.095), sz(z_shoulder), 0.19 * s, shoulder_height * s, fill=FILL_ARM, rx=8)

    shoulder = (0.0, z_shoulder)
    elbow = (0.56, z_shoulder + 0.25)
    wrist = (0.76, z_shoulder + 0.785)
    tool = (0.88, wrist[1] + 0.03)
    grasp_point = (tool[0] + grasp[2], tool[1])
    svg.line(
        sy(*shoulder[:1]), sz(shoulder[1]), sy(elbow[0]), sz(elbow[1]), stroke=FILL_ARM, sw=34
    )
    svg.line(sy(elbow[0]), sz(elbow[1]), sy(wrist[0]), sz(wrist[1]), stroke=FILL_ARM, sw=29)
    svg.line(sy(wrist[0]), sz(wrist[1]), sy(tool[0]), sz(tool[1]), stroke=FILL_ARM, sw=22)
    for y_m, z_m in (shoulder, elbow, wrist):
        svg.circle(sy(y_m), sz(z_m), 12, fill=TEAL_SOFT, stroke=TEAL, sw=2)
    svg.rect(sy(tool[0]), sz(tool[1] + body[1] / 2), body[2] * s, body[1] * s, fill=FILL_RAIL)
    svg.line(
        sy(tool[0] + body[2]),
        sz(tool[1] + 0.035),
        sy(grasp_point[0]),
        sz(tool[1] + 0.035),
        stroke=TEAL,
        sw=5,
    )
    svg.line(
        sy(tool[0] + body[2]),
        sz(tool[1] - 0.035),
        sy(grasp_point[0]),
        sz(tool[1] - 0.035),
        stroke=TEAL,
        sw=5,
    )

    svg.label(sy(0), sz(0), "rail_base", dx=18, dy=14)
    svg.label(sy(tool[0]), sz(tool[1]), "tool0", dx=18, dy=-8)
    svg.label(sy(grasp_point[0]), sz(grasp_point[1]), "grasp_center", dx=10, dy=-18)
    svg.note(f"rail {rail_box[0]:.1f} m long (into page)", ox, oy + 28)
    svg.note(f"UR10e upper arm {upper_length:.4f} m · forearm {forearm_length:.5f} m", ox, oy + 44)

    svg.line(sy(-0.35), sz(0), sy(0.45), sz(0), stroke=MUTED, sw=1, dash="4 3")
    svg.line(sy(0), sz(0), sy(0), sz(1.45), stroke=MUTED, sw=1, dash="4 3")
    svg.text(sy(0.46), sz(0) + 4, "+Y", size=11, fill=MUTED)
    svg.text(sy(0) - 18, sz(1.48), "+Z", size=11, fill=MUTED)

    fx, fy = 540.0, 500.0

    def sx(x_m: float) -> float:
        return fx + x_m * s * 0.55

    def szf(z_m: float) -> float:
        return fy - z_m * s

    svg.text(fx - 40, 72, "Front (XZ)", size=14, fill=MUTED)
    svg.rect(
        sx(-rail_box[0] / 2),
        szf(rail_box[2]),
        rail_box[0] * s * 0.55,
        rail_box[2] * s,
        fill=FILL_RAIL,
    )
    svg.rect(
        sx(-carriage_box[0] / 2),
        szf(z_carriage + carriage_box[2]),
        carriage_box[0] * s * 0.55,
        carriage_box[2] * s,
        fill=TEAL_SOFT,
        stroke=TEAL,
    )
    svg.rect(
        sx(-0.095), szf(z_shoulder), 0.19 * s * 0.55, shoulder_height * s, fill=FILL_ARM, rx=6
    )
    shoulder_f = (0.0, z_shoulder)
    elbow_f = (0.30, z_shoulder + 0.53)
    wrist_f = (-0.10, z_shoulder + 0.93)
    tool_f = (-0.10, wrist_f[1] + 0.16)
    svg.line(
        sx(shoulder_f[0]),
        szf(shoulder_f[1]),
        sx(elbow_f[0]),
        szf(elbow_f[1]),
        stroke=FILL_ARM,
        sw=34,
    )
    svg.line(
        sx(elbow_f[0]), szf(elbow_f[1]), sx(wrist_f[0]), szf(wrist_f[1]), stroke=FILL_ARM, sw=29
    )
    for x_m, z_m in (shoulder_f, elbow_f, wrist_f):
        svg.circle(sx(x_m), szf(z_m), 12, fill=TEAL_SOFT, stroke=TEAL, sw=2)
    svg.rect(
        sx(tool_f[0] - body[0] / 2),
        szf(tool_f[1] + body[2]),
        body[0] * s * 0.55,
        body[2] * s,
        fill=FILL_RAIL,
    )
    open_m = gripper["finger"]["left"]["origin_xyz_m"][1]
    svg.rect(
        sx(tool_f[0] - open_m - finger[0] / 2),
        szf(tool_f[1] + 0.07 + finger[2]),
        finger[0] * s * 0.55,
        finger[2] * s,
        fill=TEAL_SOFT,
        stroke=TEAL,
    )
    svg.rect(
        sx(tool_f[0] + open_m - finger[0] / 2),
        szf(tool_f[1] + 0.07 + finger[2]),
        finger[0] * s * 0.55,
        finger[2] * s,
        fill=TEAL_SOFT,
        stroke=TEAL,
    )

    svg.label(sx(0), szf(0), "rail_base", dx=14, dy=16)
    svg.label(sx(tool_f[0]), szf(tool_f[1]), "tool0", dx=16, dy=-4)
    svg.label(sx(tool_f[0]), szf(tool_f[1] + grasp[2]), "grasp_center", dx=18, dy=-16)
    svg.note(f"rail span {rail_box[0]:.1f} m · carriage {carriage_box[0]:.2f} m", fx - 40, fy + 28)
    svg.note(
        f"grasp_center at tool0 + ({grasp[0]:.2f}, {grasp[1]:.2f}, {grasp[2]:.2f}) m",
        fx - 40,
        fy + 44,
    )

    _ = geom
    write_svg(out / "robot-orthographic.svg", svg)


def workcell_top_and_side(
    geom: dict,
    catalog: dict,
    workcell_xacro: str,
    sensors_xacro: str,
    workcell_pose: list[float],
    out: Path,
) -> None:
    shelf = geom["shelf"]
    tray = geom["stock_tray"]
    lanes = geom["lanes"]
    station = geom["inspection_station"]
    box = geom["discard_box"]
    cam = parse_overhead_camera_xyz(workcell_xacro)
    wrist_off = parse_wrist_camera_xyz(sensors_xacro)

    width = shelf["width_m"]
    depth = shelf["depth_m"]
    retainer_d = shelf["front_retainer_depth_m"]
    retainer_h = shelf["front_retainer_height_m"]
    incline = math.radians(shelf["lane_incline_deg"])
    divider_h = shelf["divider_height_m"]
    divider_t = shelf["divider_thickness_m"]
    dividers = shelf["divider_x_m"]

    large = next(g for g in catalog["geometries"] if g["geometry_key"] == "bottle.large.standard")
    bottle_r = large["shape"]["radius_m"]
    bottle_h = large["shape"]["height_m"]

    svg = Svg(1000, 820, "Workcell top and side schematic")
    svg.caption("Workcell schematic (shelf frame)")
    svg.note(
        "From workcell_geometry.yaml and workcell.xacro. Shelf origin is the rear insertion "
        "datum.",
        24,
        42,
    )

    # --- Top view: X right, Y down-page (customer at bottom). Include tray/camera at -Y. ---
    s = 145.0
    # Place y=0 so tray (y≈-1.35) and camera (y≈-1.85) sit below the title band.
    ox, oy = 500.0, 360.0

    def tx(x_m: float) -> float:
        return ox + x_m * s

    def ty(y_m: float) -> float:
        return oy + y_m * s

    svg.text(40, 72, "Top view", size=14, fill=MUTED)

    # Overhead camera (behind tray)
    svg.circle(tx(cam[0]), ty(cam[1]), 7, fill=ACCENT)
    svg.text(tx(cam[0]) + 12, ty(cam[1]) + 4, "overhead_camera", size=11, fill=TEAL, weight="700")
    svg.line(tx(cam[0]), ty(cam[1]), tx(cam[0]), ty(cam[1] + 0.45), stroke=ACCENT, sw=1.4)

    # Stock tray
    tc = tray["center_xyz_m"]
    tw, td = tray["width_m"], tray["depth_m"]
    svg.rect(
        tx(tc[0] - tw / 2),
        ty(tc[1] - td / 2),
        tw * s,
        td * s,
        fill=FILL_TRAY,
        stroke=TEAL,
        sw=1.8,
    )
    svg.text(
        tx(tc[0]), ty(tc[1]) + 4, "stock_tray", size=12, fill=TEAL, weight="700", anchor="middle"
    )

    # Inspection station and discard box (CMB-126): fixed furniture left of the tray. The pad is
    # a disc; the box is open at the top and sits on the pad's -x axis.
    sc = station["pad_center_xyz_m"]
    pad_d = station["pad_size_xyz_m"][0]
    svg.circle(tx(sc[0]), ty(sc[1]), pad_d / 2 * s, fill=FILL_PRODUCT, stroke=TEAL, sw=1.8)
    svg.text(
        tx(sc[0]),
        ty(sc[1]) - pad_d / 2 * s - 8,
        "station",
        size=11,
        fill=TEAL,
        weight="700",
        anchor="middle",
    )
    bc = box["rim_center_xyz_m"]
    box_w, box_d = box["outer_size_xyz_m"][0], box["outer_size_xyz_m"][1]
    svg.rect(
        tx(bc[0] - box_w / 2),
        ty(bc[1] - box_d / 2),
        box_w * s,
        box_d * s,
        fill=FILL_TRAY,
        stroke=LINE,
        sw=1.8,
    )
    svg.text(
        tx(bc[0]),
        ty(bc[1]) + box_d / 2 * s + 14,
        "discard",
        size=11,
        fill=INK,
        weight="700",
        anchor="middle",
    )

    # Shelf footprint
    svg.rect(tx(-width / 2), ty(0), width * s, depth * s, fill=FILL_SHELF)
    for _name, x in dividers.items():
        svg.rect(
            tx(x - divider_t / 2),
            ty(0),
            divider_t * s,
            depth * s,
            fill="#c8d2d9",
            stroke=LINE,
            sw=1,
        )
    svg.rect(
        tx(-width / 2),
        ty(depth - retainer_d),
        width * s,
        retainer_d * s,
        fill=FILL_RETAINER,
        stroke=LINE,
    )
    for name, lane in lanes.items():
        svg.text(
            tx(lane["center_x_m"]),
            ty(depth / 2) + 4,
            name.replace("lane_", "L"),
            size=11,
            fill=TEAL,
            weight="700",
            anchor="middle",
        )

    svg.label(tx(0), ty(0), "shelf origin", dx=14, dy=-14)
    note_y = ty(depth) + 22
    svg.note(
        f"shelf {width:.1f} m × {depth:.1f} m · 6 lanes · retainer {retainer_d:.2f} m deep",
        40,
        note_y,
    )
    svg.note(
        f"tray {tw:.2f}×{td:.2f} m at shelf ({tc[0]:.2f}, {tc[1]:.2f}, {tc[2]:.2f}) m",
        40,
        note_y + 16,
    )
    svg.note(
        f"overhead_camera mount at shelf ({cam[0]:.2f}, {cam[1]:.2f}, {cam[2]:.2f}) m",
        40,
        note_y + 32,
    )
    svg.note(
        f"inspection station pad Ø{pad_d:.2f} m at shelf ({sc[0]:.2f}, {sc[1]:.2f}, {sc[2]:.2f}) m",
        40,
        note_y + 48,
    )
    svg.note(
        f"discard box {box_w:.2f}×{box_d:.2f} m, rim at shelf ({bc[0]:.2f}, {bc[1]:.2f}, {bc[2]:.2f}) m",
        40,
        note_y + 64,
    )
    svg.note(
        f"+Y toward customer / front retainer · wrist camera offset from tool0 {wrist_off} m",
        40,
        note_y + 80,
    )

    # --- Side view: Y right, Z up (compact inset under notes) ---
    ss = 180.0
    bx, by = 80.0, 740.0

    def sx(y_m: float) -> float:
        return bx + y_m * ss

    def sz(z_m: float) -> float:
        return by - z_m * ss

    svg.text(bx, note_y + 116, "Side view (lane incline)", size=14, fill=MUTED)
    bed_datum = depth - retainer_d
    rear_z = bed_datum * math.tan(incline)
    svg.line(sx(0), sz(rear_z), sx(bed_datum), sz(0), stroke=LINE, sw=2.2)
    svg.line(sx(0), sz(-0.05), sx(depth), sz(-0.05), stroke=MUTED, sw=1, dash="4 3")
    svg.rect(
        sx(depth - retainer_d),
        sz(retainer_h),
        retainer_d * ss,
        retainer_h * ss,
        fill=FILL_RETAINER,
    )
    svg.rect(
        sx(0),
        sz(divider_h),
        depth * ss,
        divider_h * ss,
        fill="none",
        stroke=MUTED,
        sw=1,
        dash="3 3",
    )
    lean = (bottle_h - retainer_h) * math.tan(incline)
    base_y = bed_datum - bottle_r
    svg.rect(
        sx(base_y - bottle_r),
        sz(bottle_h * math.cos(incline)),
        2 * bottle_r * ss,
        bottle_h * math.cos(incline) * ss,
        fill=FILL_PRODUCT,
        stroke=TEAL,
    )
    svg.note(
        f"incline {shelf['lane_incline_deg']:.1f}° · retainer {retainer_h:.2f} m · "
        f"large bottle {bottle_h:.3f} m leans {lean:.3f} m past rail face",
        bx,
        by + 42,
    )
    svg.note(
        f"rear bed rise {rear_z:.3f} m · workcell_pose world {workcell_pose[:3]}",
        bx,
        by + 58,
    )
    svg.label(sx(bed_datum), sz(0), "shelf z=0 at retainer face", dx=12, dy=16)
    write_svg(out / "workcell-top-side.svg", svg)


def combined_layout(
    geom: dict,
    workcell_xacro: str,
    workcell_pose: list[float],
    urdf_dir: Path,
    out: Path,
) -> None:
    shelf = geom["shelf"]
    tray = geom["stock_tray"]
    station = geom["inspection_station"]
    box = geom["discard_box"]
    cam = parse_overhead_camera_xyz(workcell_xacro)
    rail = (urdf_dir / "rail.xacro").read_text(encoding="utf-8")
    rail_box = parse_first_box(rail, "rail_base")
    carriage_box = parse_first_box(rail, "carriage")

    # World frame: rail_base at origin; shelf at workcell_pose
    sx0, sy0, sz0 = workcell_pose[0], workcell_pose[1], workcell_pose[2]
    width = shelf["width_m"]
    depth = shelf["depth_m"]
    tc = tray["center_xyz_m"]

    svg = Svg(980, 640, "Workcell and robot plan layout")
    svg.caption("Combined plan: robot behind the shelf")
    svg.note(
        "World frame. rail_base at origin; shelf from baseline workcell_pose. Arm works from "
        "rear.",
        24,
        42,
    )

    s = 150.0
    ox, oy = 490.0, 300.0

    def wx(x_m: float) -> float:
        return ox + x_m * s

    def wy(y_m: float) -> float:
        # Page +Y down; world +Y up-page would flip; keep world +Y down-page toward customer
        return oy - y_m * s

    # Floor grid hint
    for g in range(-3, 4):
        svg.line(wx(g), wy(-2.4), wx(g), wy(1.8), stroke="#eef1f3", sw=1)
    for g in range(-3, 3):
        svg.line(wx(-2.4), wy(g * 0.5), wx(2.4), wy(g * 0.5), stroke="#eef1f3", sw=1)

    # Rail
    svg.rect(
        wx(-rail_box[0] / 2),
        wy(rail_box[1] / 2),
        rail_box[0] * s,
        rail_box[1] * s,
        fill=FILL_RAIL,
        stroke=LINE,
        sw=1.8,
    )
    svg.rect(
        wx(-carriage_box[0] / 2),
        wy(carriage_box[1] / 2),
        carriage_box[0] * s,
        carriage_box[1] * s,
        fill=TEAL_SOFT,
        stroke=TEAL,
        sw=1.8,
    )
    svg.text(wx(0), wy(0) - 14, "carriage", size=11, fill=TEAL, weight="700", anchor="middle")
    svg.text(wx(0), wy(0) + 18, "rail_base", size=11, fill=TEAL, weight="700", anchor="middle")

    # Arm reach sketch toward shelf (+Y): schematic links, not a joint solution
    svg.line(wx(0), wy(0), wx(0), wy(sy0 * 0.55), stroke=ACCENT, sw=3.0)
    svg.line(wx(0), wy(sy0 * 0.55), wx(0.15), wy(sy0), stroke=ACCENT, sw=2.2)
    svg.circle(wx(0), wy(0.28), 5, fill=ACCENT)

    # Shelf in world
    svg.rect(
        wx(sx0 - width / 2),
        wy(sy0 + depth),
        width * s,
        depth * s,
        fill=FILL_SHELF,
        stroke=LINE,
        sw=1.8,
    )
    # Dividers
    for x in shelf["divider_x_m"].values():
        svg.rect(
            wx(sx0 + x - shelf["divider_thickness_m"] / 2),
            wy(sy0 + depth),
            shelf["divider_thickness_m"] * s,
            depth * s,
            fill="#c8d2d9",
            stroke=LINE,
            sw=0.8,
        )
    # Front retainer
    svg.rect(
        wx(sx0 - width / 2),
        wy(sy0 + depth),
        width * s,
        shelf["front_retainer_depth_m"] * s,
        fill=FILL_RETAINER,
    )
    svg.text(
        wx(sx0),
        wy(sy0 + depth / 2) + 4,
        "shelf (6 lanes)",
        size=12,
        fill=INK,
        weight="700",
        anchor="middle",
    )

    # Stock tray world
    tray_wx = sx0 + tc[0]
    tray_wy = sy0 + tc[1]
    svg.rect(
        wx(tray_wx - tray["width_m"] / 2),
        wy(tray_wy + tray["depth_m"] / 2),
        tray["width_m"] * s,
        tray["depth_m"] * s,
        fill=FILL_TRAY,
        stroke=TEAL,
        sw=1.8,
    )
    svg.text(
        wx(tray_wx),
        wy(tray_wy) + 4,
        "stock_tray",
        size=12,
        fill=TEAL,
        weight="700",
        anchor="middle",
    )

    # Inspection station and discard box world (CMB-126)
    sc = station["pad_center_xyz_m"]
    station_wx = sx0 + sc[0]
    station_wy = sy0 + sc[1]
    pad_r = station["pad_size_xyz_m"][0] / 2
    svg.circle(wx(station_wx), wy(station_wy), pad_r * s, fill=FILL_PRODUCT, stroke=TEAL, sw=1.8)
    svg.text(
        wx(station_wx),
        wy(station_wy) - pad_r * s - 8,
        "inspection station",
        size=11,
        fill=TEAL,
        weight="700",
        anchor="middle",
    )
    bc = box["rim_center_xyz_m"]
    box_wx = sx0 + bc[0]
    box_wy = sy0 + bc[1]
    box_w, box_d = box["outer_size_xyz_m"][0], box["outer_size_xyz_m"][1]
    svg.rect(
        wx(box_wx - box_w / 2),
        wy(box_wy + box_d / 2),
        box_w * s,
        box_d * s,
        fill=FILL_TRAY,
        stroke=LINE,
        sw=1.8,
    )
    svg.text(
        wx(box_wx),
        wy(box_wy) + box_d / 2 * s + 14,
        "discard box",
        size=11,
        fill=INK,
        weight="700",
        anchor="middle",
    )

    # Overhead camera world
    cam_wx = sx0 + cam[0]
    cam_wy = sy0 + cam[1]
    svg.circle(wx(cam_wx), wy(cam_wy), 7, fill=ACCENT)
    svg.text(wx(cam_wx) + 12, wy(cam_wy) + 4, "overhead_camera", size=11, fill=TEAL, weight="700")

    svg.label(wx(0), wy(0), "world / rail_base", dx=-190, dy=-30)
    svg.label(wx(sx0), wy(sy0), "shelf", dx=14, dy=-10)

    svg.note(
        f"workcell_pose = [{sx0}, {sy0}, {sz0}, ...] m · robot between tray and shelf rear",
        24,
        580,
    )
    svg.note(
        f"station pad Ø{pad_r * 2:.2f} m at world ({station_wx:.2f}, {station_wy:.2f}, "
        f"{sz0 + sc[2]:.2f}) m · discard box {box_w:.2f}×{box_d:.2f} m at "
        f"({box_wx:.2f}, {box_wy:.2f}) m",
        24,
        596,
    )
    svg.note(
        "+Y toward customer (front retainer) · arm inserts from rear (−Y side of shelf depth)",
        24,
        612,
    )
    write_svg(out / "layout-plan.svg", svg)


def lane_cross_section(geom: dict, catalog: dict, out: Path) -> None:
    shelf = geom["shelf"]
    depth = shelf["depth_m"]
    retainer_d = shelf["front_retainer_depth_m"]
    retainer_h = shelf["front_retainer_height_m"]
    incline_deg = shelf["lane_incline_deg"]
    incline = math.radians(incline_deg)
    support = shelf["support_thickness_m"]
    roller_r = shelf["roller_radius_m"]
    roller_pitch = shelf["roller_pitch_m"]
    divider_h = shelf["divider_height_m"]

    large = next(g for g in catalog["geometries"] if g["geometry_key"] == "bottle.large.standard")
    bottle_r = large["shape"]["radius_m"]
    bottle_h = large["shape"]["height_m"]
    lean = (bottle_h - retainer_h) * math.tan(incline)
    bed_datum = depth - retainer_d
    rear_z = bed_datum * math.tan(incline)

    svg = Svg(900, 420, "Lane cross-section schematic")
    svg.caption("Lane cross-section: incline, retainer, settled product")
    svg.note(
        "Numbers from workcell_geometry.yaml and product_collision_catalog.yaml (large bottle).",
        24,
        42,
    )

    s = 320.0
    ox, oy = 60.0, 360.0

    def sx(y_m: float) -> float:
        return ox + y_m * s

    def sz(z_m: float) -> float:
        return oy - z_m * s

    # Support slab under surface
    # Surface points
    y0, z0 = 0.0, rear_z
    y1, z1 = bed_datum, 0.0
    # Thicken downward along approximate normal
    nx = math.sin(incline)
    nz = math.cos(incline)
    svg.poly(
        [
            (sx(y0), sz(z0)),
            (sx(y1), sz(z1)),
            (sx(y1 + support * nx), sz(z1 - support * nz)),
            (sx(y0 + support * nx), sz(z0 - support * nz)),
        ],
        fill=FILL_SHELF,
        stroke=LINE,
        sw=1.6,
    )
    # Rollers (visual)
    count = int(depth / roller_pitch)
    for i in range(count):
        yd = (i + 0.5) * roller_pitch
        if yd > bed_datum:
            break
        zs = (bed_datum - yd) * math.tan(incline)
        cx = sx(yd - roller_r * math.sin(incline))
        cy = sz(zs - roller_r * math.cos(incline))
        svg.circle(cx, cy, roller_r * s, fill="#9aa6b0", stroke=LINE, sw=1)

    # Front retainer
    svg.rect(
        sx(depth - retainer_d),
        sz(retainer_h),
        retainer_d * s,
        retainer_h * s,
        fill=FILL_RETAINER,
    )
    # Divider ghost height
    svg.line(sx(0), sz(divider_h), sx(depth), sz(divider_h), stroke=MUTED, sw=1, dash="4 3")
    svg.note(f"divider height {divider_h:.2f} m", sx(0.05), sz(divider_h) - 8)

    # Product resting against the retainer, tilted with the bed, drawn as a parallelogram.
    contact_y = bed_datum
    # Bottle center behind the retainer face by the projected radius.
    base_center_y = contact_y - bottle_r * math.cos(incline)
    base_center_z = bottle_r * math.sin(incline)
    hh = bottle_h
    # Bed rises toward -y: the unit along the surface toward the front has dy>0, dz<0.
    along_y = math.cos(incline)
    along_z = -math.sin(incline)
    # Normal up from the bed.
    n_y = math.sin(incline)
    n_z = math.cos(incline)
    # Base corners at ±r along the surface, height along the normal.
    corners = []
    for a in (-bottle_r, bottle_r):
        for b in (0.0, hh):
            yy = base_center_y + a * along_y + b * n_y
            zz = base_center_z + a * along_z + b * n_z
            corners.append((sx(yy), sz(zz)))
    ordered = [corners[0], corners[1], corners[3], corners[2]]
    svg.poly(ordered, fill=FILL_PRODUCT, stroke=TEAL, sw=1.8)

    svg.label(sx(contact_y), sz(0), "retainer face (z=0)", dx=-20, dy=22)
    svg.label(
        sx(base_center_y), sz(base_center_z + hh * n_z * 0.55), "large bottle", dx=-100, dy=-8
    )
    svg.note(
        f"incline {incline_deg:.1f}° · rear rise {rear_z:.3f} m · lean past rail {(lean):.3f} m "
        f"(height {bottle_h:.3f} m − retainer {retainer_h:.2f} m) × tan(incline)",
        24,
        400,
    )
    svg.note(
        f"rollers radius {roller_r:.3f} m pitch {roller_pitch:.2f} m (visual); collision is the "
        "inclined plane",
        24,
        416,
    )
    write_svg(out / "lane-cross-section.svg", svg)


def perception_data_flow(out: Path) -> None:
    """Which perception producer publishes what, and who reads it."""
    svg = Svg(1000, 650, "Perception data flow schematic")
    svg.caption("Perception data flow")
    svg.note(
        "Solid boxes run on the default launch; dashed boxes start with a launch argument "
        "(lane_stock, inventory, tray_survey).",
        24,
        42,
    )
    src_x, src_w = 24, 150
    prod_x, prod_w = 215, 215
    topic_x, topic_w = 470, 250
    cons_x, cons_w = 770, 206
    rows = {"over": 66, "conf": 126, "lane": 186, "stock": 256, "inv": 326, "obs": 406, "gt": 486}
    h = 50
    svg.box(src_x, 96, src_w, 62, ["Wrist camera", "RGB-D"], fill=FILL_SHELF)
    svg.box(src_x, rows["obs"] - 6, src_w, 62, ["Overhead camera", "depth"], fill=FILL_SHELF)
    svg.box(src_x, rows["gt"] - 6, src_w, 62, ["Gazebo", "ground_truth_adapter"], fill=FILL_TRAY)
    svg.box(
        prod_x,
        rows["over"],
        prod_w,
        h,
        ["Tray overview duty", "tray_overview_perception"],
        fill=FILL_PRODUCT,
    )
    svg.box(
        prod_x,
        rows["conf"],
        prod_w,
        h,
        ["Tray confirm duty", "tray_confirm_perception"],
        fill=FILL_PRODUCT,
    )
    svg.box(prod_x, rows["lane"], prod_w, h, ["Lane survey", "lane_survey"], fill=FILL_PRODUCT)
    svg.box(
        prod_x,
        rows["stock"],
        prod_w,
        h,
        ["Lane stock estimator", "lane_stock_node"],
        fill=FILL_ARM,
        dash="5 4",
    )
    svg.box(
        prod_x,
        rows["obs"],
        prod_w,
        h,
        ["Depth obstacles", "depth_obstacle_node"],
        fill=FILL_PRODUCT,
    )
    svg.box(
        prod_x,
        rows["gt"],
        prod_w,
        h,
        ["Error evaluators", "read ground truth only"],
        fill=FILL_TRAY,
    )
    svg.box(
        topic_x,
        rows["over"],
        topic_w,
        h,
        ["/perception/tray_candidates", "hypotheses, never ingested"],
        fill="#ffffff",
    )
    svg.box(
        topic_x,
        rows["conf"],
        topic_w,
        h,
        ["/perception/object_observations", "admitted evidence"],
        fill="#ffffff",
    )
    svg.box(
        topic_x,
        rows["lane"],
        topic_w,
        h,
        ["/perception/lane_observations", "free depth, coverage"],
        fill="#ffffff",
    )
    svg.box(
        topic_x,
        rows["stock"],
        topic_w,
        h,
        ["/perception/lane_stock", "count, composition"],
        fill="#ffffff",
        dash="5 4",
    )
    svg.box(
        topic_x,
        rows["obs"],
        topic_w,
        h,
        ["/perception/obstacle_observations", "boxes"],
        fill="#ffffff",
    )
    svg.box(
        topic_x,
        rows["gt"],
        topic_w,
        h,
        ["/perception/ground_truth/*", "evaluation only"],
        fill="#ffffff",
    )
    svg.box(
        cons_x,
        rows["conf"] - 10,
        cons_w,
        130,
        ["World state", "validates observations,", "owns SKU and lane contents"],
        fill=TEAL_SOFT,
        stroke=TEAL,
    )
    svg.box(
        cons_x,
        rows["inv"] - 6,
        cons_w,
        62,
        ["Inventory", "inventory_node"],
        fill=FILL_ARM,
        dash="5 4",
    )
    svg.box(
        topic_x,
        rows["inv"],
        topic_w,
        h,
        ["/perception/inventory", "/query_inventory service"],
        fill="#ffffff",
        dash="5 4",
    )
    svg.box(
        cons_x,
        rows["obs"],
        cons_w,
        h,
        ["Planning scene", "projector"],
        fill=TEAL_SOFT,
        stroke=TEAL,
    )
    svg.box(
        cons_x,
        rows["over"],
        cons_w,
        42,
        ["Tray survey", "survey_tray (tray_survey)"],
        fill=FILL_ARM,
        dash="5 4",
    )
    svg.arrow(topic_x + topic_w, rows["over"] + 25, cons_x, rows["over"] + 25, dash="5 4")
    svg.arrow(src_x + src_w, 120, prod_x, rows["over"] + 25)
    svg.arrow(src_x + src_w, 127, prod_x, rows["conf"] + 25)
    svg.arrow(src_x + src_w, 134, prod_x, rows["lane"] + 25)
    svg.arrow(src_x + src_w, rows["obs"] + 25, prod_x, rows["obs"] + 25)
    svg.arrow(src_x + src_w, rows["gt"] + 25, prod_x, rows["gt"] + 25)
    for key in ("over", "conf", "lane", "obs"):
        svg.arrow(prod_x + prod_w, rows[key] + 25, topic_x, rows[key] + 25)
    svg.arrow(prod_x + prod_w, rows["gt"] + 25, topic_x, rows["gt"] + 25, dash="2 3")
    svg.arrow(prod_x + prod_w, rows["stock"] + 25, topic_x, rows["stock"] + 25, dash="5 4")
    svg.arrow(
        prod_x + prod_w / 2, rows["lane"] + h, prod_x + prod_w / 2, rows["stock"], dash="5 4"
    )
    svg.arrow(topic_x + topic_w, rows["conf"] + 25, cons_x, rows["conf"] + 25)
    svg.arrow(topic_x + topic_w, rows["lane"] + 25, cons_x, rows["lane"] + 25)
    svg.arrow(topic_x + topic_w, rows["obs"] + 25, cons_x, rows["obs"] + 25)
    svg.arrow(topic_x + topic_w, rows["stock"] + 25, cons_x + 60, rows["inv"] - 6, dash="5 4")
    svg.arrow(cons_x, rows["inv"] + 25, topic_x + topic_w, rows["inv"] + 25, dash="5 4")
    svg.note(
        "The estimator and the inventory read the lane policy and ledger from the world state. "
        "Nothing consumes /perception/lane_stock or the inventory.",
        24,
        570,
    )
    svg.note(
        "The tray survey reads the candidates and the confirm duty's observations. With survey_turn_replace",
        24,
        588,
    )
    svg.note(
        "(off by default) it also turns a product and publishes /perception/tray_product_replaced.",
        24,
        604,
    )
    svg.note(
        "The inspection station (on by default) is a second consumer: it reads the confirm duty's "
        "observations and asks /identify_object.",
        24,
        620,
    )
    write_svg(out / "perception-data-flow.svg", svg)


def identity_ladder(out: Path) -> None:
    """The identity escalation ladder of /identify_object."""
    svg = Svg(1000, 562, "Identity ladder schematic")
    svg.caption("Identity ladder: cheapest evidence first, never a guess")
    svg.note("Per object: the first look plus up to max_relooks more (default 3).", 24, 42)
    svg.rect(14, 62, 226, 290, fill="none", stroke=MUTED, sw=1, rx=8, dash="4 3")
    svg.note("evidence from the looks so far", 24, 80)
    svg.box(
        24,
        92,
        206,
        70,
        ["Barcode close-ups", "decoded to a GTIN", "check digit verified"],
        fill=FILL_ARM,
    )
    svg.box(
        24, 172, 206, 70, ["Label text", "read from the object's", "own columns"], fill=FILL_ARM
    )
    svg.box(
        24,
        252,
        206,
        70,
        ["Embedding", "ranks registered products,", "a shortlist only"],
        fill=FILL_ARM,
    )
    rx, rw = 330, 270
    ys = [92, 182, 272, 362]
    rungs = [
        ("1  Barcode", "a registered GTIN: exact match", TEAL_SOFT, TEAL),
        (
            "2  Label text, second reader if open",
            "one product, clear margin over",
            TEAL_SOFT,
            TEAL,
        ),
        ("3  Not yet", "facing estimate, suggested turn", FILL_PRODUCT, TEAL),
        ("4  Needs human", "the look budget is spent", FILL_TRAY, LINE),
    ]
    second = [
        "",
        "the runner-up; in the embedding's top 3",
        "or a new view; look again",
        "nothing is named",
    ]
    for index, (title, line, fill, stroke) in enumerate(rungs):
        lines = [title, line] + ([second[index]] if second[index] else [])
        svg.box(rx, ys[index], rw, 70, lines, fill=fill, stroke=stroke)
        if index:
            svg.arrow(rx + rw / 2, ys[index - 1] + 70, rx + rw / 2, ys[index], dash="5 4")
            svg.note(
                "budget spent" if index == 3 else "not decided", rx + rw / 2 + 8, ys[index] - 6
            )
    svg.arrow(230, 127, rx, 127)
    svg.arrow(230, 207, rx, 217)
    svg.arrow(230, 287, rx, 237, dash="5 4")
    ox, ow = 700, 270
    svg.box(
        ox,
        92,
        ow,
        70,
        ["IDENTIFIED", "SKU and GTIN", "rung: barcode or text"],
        fill=TEAL_SOFT,
        stroke=TEAL,
    )
    svg.box(
        ox,
        272,
        ow,
        70,
        [
            "NOT_YET",
            "guidance: suggested_turn_deg or a new view;",
            "the survey looks again, or turns (optional)",
        ],
        fill=FILL_PRODUCT,
        stroke=TEAL,
    )
    svg.box(
        ox,
        362,
        ow,
        70,
        ["NEEDS_HUMAN", "unregistered look-alikes end here;", "the tray candidate is not picked"],
        fill=FILL_TRAY,
    )
    svg.arrow(rx + rw, 127, ox, 127)
    svg.arrow(rx + rw, 217, ox, 150)
    svg.arrow(rx + rw, 307, ox, 307)
    svg.arrow(rx + rw, 397, ox, 397)
    svg.box(
        ox,
        452,
        ow,
        56,
        ["UNKNOWN", "valid GTIN nobody registered, or no sidecar"],
        fill=FILL_TRAY,
        dash="5 4",
    )
    svg.note(
        "After NOT_YET the tray survey looks again from another azimuth and calls again with the same object_key.",
        24,
        504,
    )
    svg.note(
        "The tray survey's own turn is off by default (survey_turn_replace); the inspection station "
        "starts the same action server.",
        24,
        522,
    )
    svg.note(
        "On the station (the default path), a front the tray survey cannot name is turned 45 degrees "
        "at a time and looked at until named or a full turn is covered.",
        24,
        540,
    )
    write_svg(out / "identity-ladder.svg", svg)


def inspection_station_cycle(out: Path) -> None:
    """The CMB-126 station divert: place, look, turn, route or discard."""
    svg = Svg(1000, 560, "Inspection station cycle schematic")
    svg.caption("Inspection station: a named product is routed, an unnameable one is discarded")
    svg.note(
        "Default composition (inspect_station:=true). The campaign diverts only an "
        "IDENTITY_UNRESOLVED tray refutation whose class has an anchor lane.",
        24,
        42,
    )

    w, h = 210.0, 74.0
    y1 = 88.0
    svg.box(24, y1, w, h, ["Tray front refuted", "IDENTITY_UNRESOLVED", "the tray cannot name it"])
    svg.box(
        270,
        y1,
        w,
        h,
        [
            "Place on the station",
            "fixed pad, world (-1.10, -0.80) m",
            "always empty, never storage",
        ],
    )
    svg.box(
        516,
        y1,
        w,
        h,
        ["Look from the 36° stance", "0.30 m (0.38 m for tall products)", "one face per look"],
    )
    svg.box(
        762,
        y1,
        w,
        h,
        ["Named on this face?", "the ladder read the flavour word", "no contradicting word"],
    )
    for x in (234, 480, 726):
        svg.arrow(x, y1 + h / 2, x + 36, y1 + h / 2)

    # Match: refresh, then pin the named lane.
    svg.arrow(867, y1 + h, 867, 214)
    svg.text(875, 196, "yes", size=11, fill=TEAL, weight="700")
    svg.box(
        762,
        218,
        210,
        78,
        ["MATCH: route it", "wait for a fresh station verdict", "then pin the named lane"],
        fill=TEAL_SOFT,
        stroke=TEAL,
    )

    # No name: one 45-degree step, then look again.
    svg.line(762, y1 + 24, 716, y1 + 24)
    svg.arrow(716, y1 + 24, 716, 214)
    svg.text(724, 196, "no", size=11, fill=MUTED, weight="700")
    svg.box(
        450,
        218,
        250,
        86,
        ["Turn one step", "set down, release, retreat, look again", "8 × 45° = 360° capability"],
        fill=FILL_PRODUCT,
        stroke=TEAL,
    )
    svg.arrow(470, 218, 570, y1 + h)
    svg.text(474, 202, "look again", size=11, fill=MUTED, weight="500")

    # Exhausted: discard, never a lane.
    svg.arrow(575, 304, 575, 348)
    svg.box(
        450,
        352,
        250,
        82,
        [
            "Exhausted: discard",
            "release into the box at (-1.48, -0.80) m",
            "scrapped, leaves stock, never a lane",
        ],
        fill=FILL_TRAY,
        stroke=LINE,
    )

    svg.box(
        24,
        218,
        380,
        86,
        [
            "Reserved and safe",
            "one product on the pad at a time; never storage",
            "an unmatched product is never placed in a lane",
        ],
    )
    svg.box(
        24,
        322,
        380,
        86,
        [
            "Cleanup and budget",
            "a product left on the pad is a fault to clear",
            "at most two station inspections per run",
        ],
    )

    svg.note(
        "inspect_station:=false restores the previous behaviour: an unresolved front is left for a "
        "human and the station stays passive.",
        24,
        466,
    )
    svg.note(
        "The station starts the turn-and-replace and viewpoint servers it composes; the tray "
        "survey's own turn stays optional.",
        24,
        484,
    )
    svg.note(
        "The box is not a lane: world state removes a discarded product and records it scrapped.",
        24,
        502,
    )
    write_svg(out / "inspection-station.svg", svg)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=None,
        help="Repository root containing ros_ws/ and website/",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=None,
        help="Output directory for SVGs (default: website/static/img/schematics)",
    )
    args = parser.parse_args()
    script = Path(__file__).resolve()
    repo = args.repo_root.resolve() if args.repo_root else repo_root_from_script(script)
    desc = repo / "ros_ws/src/restocker_description"
    gazebo = repo / "ros_ws/src/restocker_gazebo"
    out = args.out.resolve() if args.out else repo / "website/static/img/schematics"

    workcell = load_yaml(desc / "config/workcell_geometry.yaml")
    gripper = load_yaml(desc / "config/gripper_geometry.yaml")
    catalog = load_yaml(desc / "config/product_collision_catalog.yaml")
    baseline = load_yaml(gazebo / "config/baseline_products.yaml")
    workcell_pose = [float(v) for v in baseline["workcell_pose"]]
    urdf_dir = desc / "urdf"
    workcell_xacro = (urdf_dir / "workcell.xacro").read_text(encoding="utf-8")
    sensors_xacro = (urdf_dir / "sensors.xacro").read_text(encoding="utf-8")

    out.mkdir(parents=True, exist_ok=True)
    robot_side_and_front(workcell, gripper, urdf_dir, out)
    workcell_top_and_side(workcell, catalog, workcell_xacro, sensors_xacro, workcell_pose, out)
    combined_layout(workcell, workcell_xacro, workcell_pose, urdf_dir, out)
    lane_cross_section(workcell, catalog, out)
    perception_data_flow(out)
    identity_ladder(out)
    inspection_station_cycle(out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
