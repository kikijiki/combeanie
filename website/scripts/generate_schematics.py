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
ORANGE = "#e8a33d"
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
        cap: str = "butt",
    ) -> None:
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
        cap_attr = f' stroke-linecap="{cap}"' if cap != "butt" else ""
        self.add(
            f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" '
            f'stroke="{stroke}" stroke-width="{sw}"{cap_attr}{dash_attr}/>'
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
        size: float = 11.5,
        color: str = TEAL,
        anchor: str | None = None,
    ) -> None:
        end_x = x + dx
        end_y = y + dy
        if anchor is None:
            anchor = "end" if dx < 0 else "start"
        shelf = -10.0 if anchor == "end" else 10.0
        text_x = end_x + shelf + (-5.0 if anchor == "end" else 5.0)
        self.circle(x, y, 3.2, fill=color, stroke="#ffffff", sw=1.2)
        self.line(x, y, end_x, end_y, stroke=color, sw=1.15)
        self.line(end_x, end_y, end_x + shelf, end_y, stroke=color, sw=1.15)
        self.text(text_x, end_y + 4, name, size=size, fill=color, weight="700", anchor=anchor)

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


def header(svg: Svg, title: str, subtitle: str) -> None:
    """Shared schematic header: crisp title, subtitle, and thin divider."""
    svg.text(48, 46, title, size=25, fill=INK, weight="700")
    svg.note(subtitle, 48, 70, size=12.5)
    svg.line(48, 88, svg.width - 48, 88, stroke="#d4e4df", sw=1.0)


def card(svg: Svg, x: float, y: float, w: float, h: float, title: str) -> None:
    """A quiet panel that keeps one view and its annotations together."""
    svg.rect(x, y, w, h, fill="#f6faf9", stroke="#d4e4df", sw=1.2, rx=14)
    svg.text(x + 22, y + 28, title.upper(), size=10.5, fill=TEAL, weight="700")


def badge_text(
    svg: Svg,
    cx: float,
    cy: float,
    text: str,
    *,
    fill: str = "#ffffff",
    stroke: str = "#d4e4df",
    text_fill: str = INK,
    size: float = 11.0,
    weight: str = "700",
    pad_x: float = 10.0,
    pad_y: float = 5.0,
) -> None:
    """Centered label with a subtle rounded pill so underlying lines never strike through it."""
    est_w = len(text) * size * 0.58 + pad_x * 2
    est_h = size + pad_y * 2
    svg.rect(
        cx - est_w / 2,
        cy - est_h / 2,
        est_w,
        est_h,
        fill=fill,
        stroke=stroke,
        sw=0.9,
        rx=est_h / 2,
        opacity=0.94,
    )
    svg.text(cx, cy + size * 0.35, text, size=size, fill=text_fill, weight=weight, anchor="middle")


def robot_joint(svg: Svg, cx: float, cy: float, r: float = 10.5) -> None:
    """A layered mechanical revolute joint."""
    svg.circle(cx, cy, r, fill=TEAL_SOFT, stroke=TEAL, sw=2.0)
    svg.circle(cx, cy, r * 0.42, fill="#ffffff", stroke=TEAL, sw=1.2)


def link(
    svg: Svg,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    *,
    width: float,
    fill: str = "#eef3f5",
    edge: str = "#9fb3ba",
) -> None:
    """A robot link: a rounded body with a crisp edge."""
    svg.line(x1, y1, x2, y2, stroke=edge, sw=width + 3.0, cap="round")
    svg.line(x1, y1, x2, y2, stroke=fill, sw=width, cap="round")


def oriented_rect(
    svg: Svg,
    ox: float,
    oy: float,
    ux: float,
    uy: float,
    px: float,
    py: float,
    u0: float,
    u1: float,
    p0: float,
    p1: float,
    *,
    fill: str,
    stroke: str,
    sw: float = 1.2,
) -> None:
    """Draw a rectangle in an arbitrary 2D orthonormal frame (u, p) rooted at (ox, oy)."""
    pts = [
        (ox + ux * u0 + px * p0, oy + uy * u0 + py * p0),
        (ox + ux * u1 + px * p0, oy + uy * u1 + py * p0),
        (ox + ux * u1 + px * p1, oy + uy * u1 + py * p1),
        (ox + ux * u0 + px * p1, oy + uy * u0 + py * p1),
    ]
    svg.poly(pts, fill=fill, stroke=stroke, sw=sw)


def dim_h(
    svg: Svg,
    x1: float,
    x2: float,
    y: float,
    text: str,
    *,
    text_y: float | None = None,
    color: str = MUTED,
    size: float = 10.5,
) -> None:
    left, right = min(x1, x2), max(x1, x2)
    svg.line(left, y, right, y, stroke=color, sw=1.0)
    svg.line(left, y - 5, left, y + 5, stroke=color, sw=1.0)
    svg.line(right, y - 5, right, y + 5, stroke=color, sw=1.0)
    svg.poly(
        [(left, y), (left + 7.5, y - 3.2), (left + 7.5, y + 3.2)], fill=color, stroke=color, sw=0.8
    )
    svg.poly(
        [(right, y), (right - 7.5, y - 3.2), (right - 7.5, y + 3.2)],
        fill=color,
        stroke=color,
        sw=0.8,
    )
    svg.text(
        (left + right) / 2,
        (text_y if text_y is not None else y - 7),
        text,
        size=size,
        fill=color,
        weight="600",
        anchor="middle",
    )


def dim_v(
    svg: Svg,
    x: float,
    y1: float,
    y2: float,
    text: str,
    *,
    text_x: float | None = None,
    color: str = MUTED,
    size: float = 10.5,
    anchor: str = "start",
) -> None:
    top, bottom = min(y1, y2), max(y1, y2)
    svg.line(x, top, x, bottom, stroke=color, sw=1.0)
    svg.line(x - 5, top, x + 5, top, stroke=color, sw=1.0)
    svg.line(x - 5, bottom, x + 5, bottom, stroke=color, sw=1.0)
    svg.poly(
        [(x, top), (x - 3.2, top + 7.5), (x + 3.2, top + 7.5)], fill=color, stroke=color, sw=0.8
    )
    svg.poly(
        [(x, bottom), (x - 3.2, bottom - 7.5), (x + 3.2, bottom - 7.5)],
        fill=color,
        stroke=color,
        sw=0.8,
    )
    svg.text(
        (text_x if text_x is not None else x + 8),
        (top + bottom) / 2 + 4,
        text,
        size=size,
        fill=color,
        weight="600",
        anchor=anchor,
    )


def axis_triad(
    svg: Svg,
    x: float,
    y: float,
    horizontal: str,
    vertical: str,
    *,
    length: float = 28.0,
) -> None:
    svg.arrow(x, y, x + length, y, stroke=MUTED, sw=1.2)
    svg.arrow(x, y, x, y - length, stroke=MUTED, sw=1.2)
    svg.text(x + length + 6, y + 3.5, horizontal, size=10, fill=MUTED, weight="700")
    svg.text(x, y - length - 7, vertical, size=10, fill=MUTED, weight="700", anchor="middle")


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

    # One consistent 3D bent pose (x, y, z) in metres, projected onto both views at 1:1 scale.
    # Link lengths match UR10e nominal kinematics: |upper|=0.6127 m, |forearm|=0.5715 m.
    shoulder_3d = (0.00, 0.00, z_shoulder)
    elbow_3d = (0.26, 0.46, z_shoulder + 0.31)
    wrist_3d = (-0.08, 0.70, z_shoulder + 0.7017)
    wrist_link_vec = (0.00, 0.115, 0.125)  # |wrist_to_tool0| = 0.170 m
    tool_3d = (
        wrist_3d[0] + wrist_link_vec[0],
        wrist_3d[1] + wrist_link_vec[1],
        wrist_3d[2] + wrist_link_vec[2],
    )
    w_len = math.hypot(wrist_link_vec[0], wrist_link_vec[1], wrist_link_vec[2])
    t_dir = (wrist_link_vec[0] / w_len, wrist_link_vec[1] / w_len, wrist_link_vec[2] / w_len)
    grasp_3d = (
        tool_3d[0] + t_dir[0] * grasp[2],
        tool_3d[1] + t_dir[1] * grasp[2],
        tool_3d[2] + t_dir[2] * grasp[2],
    )

    svg = Svg(1200, 760, "Robot orthographic schematic")
    header(
        svg,
        "Rail-mounted Universal Robots UR10e",
        "Two orthographic views of the same 3D bent pose (1:1 scale). "
        "UR10e links from ur_description 3.5.1; rail and gripper are project-owned.",
    )

    card(svg, 40, 106, 540, 616, "Side view (YZ)")
    card(svg, 620, 106, 540, 616, "Front view (XZ)")

    # Shared isotropic scale and floor datum so joints align horizontally across both panels.
    scale = 235.0
    floor_y = 562.0

    # ---------------------------------------------------------------- side view (YZ)
    side_ox = 188.0

    def sy(y_m: float) -> float:
        return side_ox + y_m * scale

    def sz(z_m: float) -> float:
        return floor_y - z_m * scale

    # Subtle height reference grid lines
    for z_ref in (0.5, 1.0):
        svg.line(64, sz(z_ref), 556, sz(z_ref), stroke="#e8f0ee", sw=0.9)
    svg.line(64, sz(0), 556, sz(0), stroke="#b7c6cb", sw=1.2, dash="5 4")

    # Rail, carriage, and UR base pedestal (bottom to top)
    svg.rect(
        sy(-rail_box[1] / 2),
        sz(rail_box[2]),
        rail_box[1] * scale,
        rail_box[2] * scale,
        fill=FILL_RAIL,
        stroke="#9fb3ba",
        sw=1.3,
        rx=3,
    )
    svg.rect(
        sy(-carriage_box[1] / 2),
        sz(z_carriage + carriage_box[2]),
        carriage_box[1] * scale,
        carriage_box[2] * scale,
        fill=TEAL_SOFT,
        stroke=TEAL,
        sw=1.5,
        rx=5,
    )
    svg.rect(
        sy(-0.085),
        sz(z_shoulder),
        0.17 * scale,
        shoulder_height * scale,
        fill=FILL_ARM,
        stroke="#9fb3ba",
        sw=1.2,
        rx=6,
    )

    # Arm links: shoulder -> elbow -> wrist -> tool0
    link(svg, sy(shoulder_3d[1]), sz(shoulder_3d[2]), sy(elbow_3d[1]), sz(elbow_3d[2]), width=22)
    link(svg, sy(elbow_3d[1]), sz(elbow_3d[2]), sy(wrist_3d[1]), sz(wrist_3d[2]), width=18)
    link(svg, sy(wrist_3d[1]), sz(wrist_3d[2]), sy(tool_3d[1]), sz(tool_3d[2]), width=14)

    # Connected parallel-jaw gripper in Side (YZ): palm bolted flush at tool0, fingers flush on palm
    sy_tool, sz_tool = sy(tool_3d[1]), sz(tool_3d[2])
    uy_px = sy(tool_3d[1] + t_dir[1]) - sy_tool
    uz_px = sz(tool_3d[2] + t_dir[2]) - sz_tool
    u_norm = math.hypot(uy_px, uz_px)
    ux_s, uy_s = uy_px / u_norm, uz_px / u_norm
    px_s, py_s = -uy_s, ux_s

    body_len_px = body[2] * scale
    body_half_w_px = (body[1] / 2) * scale
    finger_len_px = finger[2] * scale
    finger_t_px = finger[1] * scale
    jaw_offset_px = 0.036 * scale

    # Tool flange collar at tool0
    oriented_rect(
        svg,
        sy_tool,
        sz_tool,
        ux_s,
        uy_s,
        px_s,
        py_s,
        -4.0,
        2.0,
        -9.0,
        9.0,
        fill="#b7c6cb",
        stroke=LINE,
        sw=1.0,
    )
    # Gripper palm body (0 .. body_len along tool axis)
    oriented_rect(
        svg,
        sy_tool,
        sz_tool,
        ux_s,
        uy_s,
        px_s,
        py_s,
        0.0,
        body_len_px,
        -body_half_w_px,
        body_half_w_px,
        fill="#cfd8dc",
        stroke="#6f8089",
        sw=1.3,
    )
    # Two orange parallel fingers attached flush to the front face of the palm (body_len .. body_len+finger_len)
    for sign in (-1.0, 1.0):
        c_p = sign * jaw_offset_px
        oriented_rect(
            svg,
            sy_tool,
            sz_tool,
            ux_s,
            uy_s,
            px_s,
            py_s,
            body_len_px,
            body_len_px + finger_len_px,
            c_p - finger_t_px / 2,
            c_p + finger_t_px / 2,
            fill=ORANGE,
            stroke="#b07222",
            sw=1.1,
        )

    # Joints drawn on top of links
    for pt in (shoulder_3d, elbow_3d, wrist_3d):
        robot_joint(svg, sy(pt[1]), sz(pt[2]), r=10.5)

    # Side callouts (zero line crossings)
    svg.label(sy(0), sz(0), "rail_base", dx=-44, dy=26, size=11)
    svg.label(
        sy(carriage_box[1] / 2),
        sz(z_carriage + carriage_box[2] / 2),
        "carriage",
        dx=34,
        dy=0,
        size=11,
    )
    svg.label(sy(tool_3d[1]), sz(tool_3d[2]), "tool0", dx=-42, dy=-44, size=11)
    svg.label(sy(grasp_3d[1]), sz(grasp_3d[2]), "grasp_center", dx=32, dy=18, size=11, color=TEAL)
    svg.circle(sy(grasp_3d[1]), sz(grasp_3d[2]), 3.5, fill=ORANGE, stroke="#ffffff", sw=1.2)

    axis_triad(svg, 514, 560, "+Y", "+Z", length=26)

    # Footer notes inside left card
    svg.line(62, 622, 558, 622, stroke="#d4e4df", sw=1.0)
    svg.text(
        64,
        646,
        f"Upper arm {upper_length:.4f} m  ·  forearm {forearm_length:.5f} m",
        size=11,
        fill=MUTED,
        weight="500",
    )
    svg.text(
        64,
        668,
        f"Shoulder axis z = {z_shoulder:.3f} m  ·  tool0 z = {tool_3d[2]:.3f} m",
        size=11,
        fill=MUTED,
        weight="500",
    )
    svg.text(
        64,
        690,
        f"grasp_center = tool0 + ({grasp[0]:.2f}, {grasp[1]:.2f}, {grasp[2]:.2f}) m",
        size=11,
        fill=MUTED,
        weight="500",
    )

    # ---------------------------------------------------------------- front view (XZ)
    front_ox = 890.0

    def fx(x_m: float) -> float:
        return front_ox + x_m * scale

    def fz(z_m: float) -> float:
        return floor_y - z_m * scale

    for z_ref in (0.5, 1.0):
        svg.line(644, fz(z_ref), 1136, fz(z_ref), stroke="#e8f0ee", sw=0.9)
    svg.line(644, fz(0), 1136, fz(0), stroke="#b7c6cb", sw=1.2, dash="5 4")

    # Broken rail at true 1:1 scale so robot and gripper keep exact proportions
    rail_vis_half = 0.86
    rx_left, rx_right = fx(-rail_vis_half), fx(rail_vis_half)
    ry_top, ry_bot = fz(rail_box[2]), fz(0)
    ry_mid = (ry_top + ry_bot) / 2
    rail_poly = [
        (rx_left + 8, ry_top),
        (rx_right - 8, ry_top),
        (rx_right - 2, ry_mid - 4),
        (rx_right - 10, ry_mid + 4),
        (rx_right - 4, ry_bot),
        (rx_left + 4, ry_bot),
        (rx_left + 10, ry_mid + 4),
        (rx_left + 2, ry_mid - 4),
    ]
    svg.poly(rail_poly, fill=FILL_RAIL, stroke="#9fb3ba", sw=1.3)

    svg.rect(
        fx(-carriage_box[0] / 2),
        fz(z_carriage + carriage_box[2]),
        carriage_box[0] * scale,
        carriage_box[2] * scale,
        fill=TEAL_SOFT,
        stroke=TEAL,
        sw=1.5,
        rx=5,
    )
    svg.rect(
        fx(-0.085),
        fz(z_shoulder),
        0.17 * scale,
        shoulder_height * scale,
        fill=FILL_ARM,
        stroke="#9fb3ba",
        sw=1.2,
        rx=6,
    )

    # All three arm links connected: shoulder -> elbow -> wrist -> tool0!
    link(svg, fx(shoulder_3d[0]), fz(shoulder_3d[2]), fx(elbow_3d[0]), fz(elbow_3d[2]), width=22)
    link(svg, fx(elbow_3d[0]), fz(elbow_3d[2]), fx(wrist_3d[0]), fz(wrist_3d[2]), width=18)
    link(svg, fx(wrist_3d[0]), fz(wrist_3d[2]), fx(tool_3d[0]), fz(tool_3d[2]), width=14)

    # Connected parallel-jaw gripper in Front (XZ): flange -> palm -> fingers
    fx_tool, fz_tool = fx(tool_3d[0]), fz(tool_3d[2])
    body_w_f = body[0] * scale
    body_h_f = (body[2] * t_dir[2]) * scale
    finger_h_f = (finger[2] * t_dir[2]) * scale
    finger_w_f = finger[1] * scale
    jaw_x_off = 0.044 * scale

    # Tool flange collar at tool0
    svg.rect(fx_tool - 9, fz_tool - 2, 18, 6, fill="#b7c6cb", stroke=LINE, sw=1.0, rx=1.5)
    # Gripper palm sitting flush on tool0
    svg.rect(
        fx_tool - body_w_f / 2,
        fz_tool - body_h_f,
        body_w_f,
        body_h_f,
        fill="#cfd8dc",
        stroke="#6f8089",
        sw=1.3,
        rx=3,
    )
    # Two orange fingers sitting flush on top of gripper palm
    for sign in (-1.0, 1.0):
        svg.rect(
            fx_tool + sign * jaw_x_off - finger_w_f / 2,
            fz_tool - body_h_f - finger_h_f,
            finger_w_f,
            finger_h_f,
            fill=ORANGE,
            stroke="#b07222",
            sw=1.1,
            rx=1.5,
        )

    # Joints drawn on top of links
    for pt in (shoulder_3d, elbow_3d, wrist_3d):
        robot_joint(svg, fx(pt[0]), fz(pt[2]), r=10.5)

    # Front callouts
    svg.label(fx(0), fz(0), "rail_base", dx=-52, dy=26, size=11)
    svg.label(
        fx(carriage_box[0] / 2),
        fz(z_carriage + carriage_box[2] / 2),
        "carriage",
        dx=38,
        dy=0,
        size=11,
    )
    svg.label(fx(tool_3d[0]), fz(tool_3d[2]), "tool0", dx=-56, dy=6, size=11)
    svg.label(fx(grasp_3d[0]), fz(grasp_3d[2]), "grasp_center", dx=46, dy=-30, size=11, color=TEAL)
    svg.circle(fx(grasp_3d[0]), fz(grasp_3d[2]), 3.5, fill=ORANGE, stroke="#ffffff", sw=1.2)

    axis_triad(svg, 1106, 560, "+X", "+Z", length=26)

    # Footer notes inside right card
    svg.line(642, 622, 1138, 622, stroke="#d4e4df", sw=1.0)
    svg.text(
        644,
        646,
        f"Rail span {rail_box[0]:.2f} m (broken to fit 1:1 scale)  ·  carriage {carriage_box[0]:.2f} m",
        size=11,
        fill=MUTED,
        weight="500",
    )
    svg.text(
        644,
        668,
        f"Gripper body {body[0]:.2f} × {body[1]:.2f} × {body[2]:.2f} m  ·  fingers {finger[2]:.2f} m",
        size=11,
        fill=MUTED,
        weight="500",
    )
    svg.text(
        644,
        690,
        f"grasp_center = tool0 + {grasp[2]:.2f} m along the tool axis",
        size=11,
        fill=MUTED,
        weight="500",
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
    divider_t = shelf["divider_thickness_m"]
    divider_h = shelf["divider_height_m"]
    support_t = shelf["support_thickness_m"]
    wz = workcell_pose[2]

    svg = Svg(1200, 760, "Workcell top and side schematic")
    header(
        svg,
        "Workcell: plan and front elevation",
        f"Shelf frame for the plan; world heights for the elevation · "
        f"workcell_pose = ({workcell_pose[0]:.2f}, {workcell_pose[1]:.2f}, {wz:.2f}) m",
    )

    card(svg, 40, 106, 700, 616, "Top view (shelf frame)")
    card(svg, 760, 106, 400, 616, "Front elevation (XZ, world z)")

    # ---------------------------------------------------------------- top view
    s = 148.0
    ox, oy = 420.0, 362.0

    def tx(x_m: float) -> float:
        return ox + x_m * s

    def ty(y_m: float) -> float:
        return oy - y_m * s

    # Subtle 0.5 m grid kept strictly inside the plot bounds
    for g in range(-3, 4):
        gx = tx(g * 0.5)
        if 70 <= gx <= 716:
            svg.line(gx, ty(-2.05), gx, ty(1.22), stroke="#e8f0ee", sw=0.9)
    for g in range(-4, 3):
        gy = ty(g * 0.5)
        if 150 <= gy <= 690:
            svg.line(tx(-1.85), gy, tx(1.50), gy, stroke="#e8f0ee", sw=0.9)

    # Shelf + dividers + front retainer
    svg.rect(
        tx(-width / 2),
        ty(depth),
        width * s,
        depth * s,
        fill=FILL_SHELF,
        stroke=TEAL,
        sw=1.6,
        rx=4,
    )
    for x in shelf["divider_x_m"].values():
        svg.rect(
            tx(x - divider_t / 2),
            ty(depth),
            divider_t * s,
            depth * s,
            fill="#c8d2d9",
            stroke=LINE,
            sw=0.75,
        )
    svg.rect(
        tx(-width / 2),
        ty(depth),
        width * s,
        retainer_d * s,
        fill=FILL_RETAINER,
    )
    for name, lane in lanes.items():
        svg.text(
            tx(lane["center_x_m"]),
            ty(depth - 0.20),
            name.replace("lane_", "L"),
            size=10.5,
            fill=TEAL,
            weight="700",
            anchor="middle",
        )
    badge_text(
        svg, tx(0), ty(0.28), "shelf", fill="#ffffff", stroke="#c7dad4", text_fill=INK, size=11
    )

    # True rail line in shelf frame: y_world = 0 -> y_shelf = -workcell_pose[1] (-0.55 m)
    rail_y_shelf = -workcell_pose[1]
    rail_y_str = f"−{abs(rail_y_shelf):.2f} m" if rail_y_shelf < 0 else f"{rail_y_shelf:.2f} m"
    svg.line(
        tx(-1.68),
        ty(rail_y_shelf),
        tx(1.28),
        ty(rail_y_shelf),
        stroke="#9fb3ba",
        sw=1.2,
        dash="6 5",
    )
    badge_text(
        svg,
        tx(-1.26),
        ty(rail_y_shelf),
        f"rail line (y = {rail_y_str})",
        fill="#f6faf9",
        stroke="#d4e4df",
        text_fill=MUTED,
        size=9.5,
        weight="600",
        pad_x=7,
        pad_y=3,
    )

    # Stock tray
    tc = tray["center_xyz_m"]
    tw, td = tray["width_m"], tray["depth_m"]
    svg.rect(
        tx(tc[0] - tw / 2),
        ty(tc[1] + td / 2),
        tw * s,
        td * s,
        fill=FILL_TRAY,
        stroke=TEAL,
        sw=1.6,
        rx=5,
    )
    svg.text(
        tx(tc[0]), ty(tc[1]) + 4, "stock tray", size=11.5, fill=TEAL, weight="700", anchor="middle"
    )

    # Inspection station pad and discard box
    sc = station["pad_center_xyz_m"]
    pad_d = station["pad_size_xyz_m"][0]
    svg.circle(tx(sc[0]), ty(sc[1]), pad_d / 2 * s, fill=FILL_PRODUCT, stroke=TEAL, sw=1.6)
    svg.label(tx(sc[0]), ty(sc[1]) - pad_d / 2 * s, "inspection pad", dx=-12, dy=-36, size=10.5)

    bc = box["rim_center_xyz_m"]
    box_w, box_d = box["outer_size_xyz_m"][0], box["outer_size_xyz_m"][1]
    svg.rect(
        tx(bc[0] - box_w / 2),
        ty(bc[1] + box_d / 2),
        box_w * s,
        box_d * s,
        fill=FILL_TRAY,
        stroke=LINE,
        sw=1.6,
        rx=4,
    )
    svg.text(
        tx(bc[0]),
        ty(bc[1] - box_d / 2) + 18,
        "discard box",
        size=10.5,
        fill=INK,
        weight="700",
        anchor="middle",
    )

    # Overhead camera mast
    svg.circle(tx(cam[0]), ty(cam[1]), 6.5, fill=TEAL, stroke="#ffffff", sw=1.5)
    svg.text(
        tx(cam[0]),
        ty(cam[1]) + 22,
        "overhead camera",
        size=10.5,
        fill=TEAL,
        weight="700",
        anchor="middle",
    )

    # Dimensions (non-overlapping!)
    dim_h(svg, tx(-width / 2), tx(width / 2), ty(1.12), f"{width:.2f} m", text_y=ty(1.12) - 8)
    dim_v(svg, tx(1.34), ty(depth), ty(0), f"{depth:.2f} m", text_x=tx(1.34) + 8)
    # Place stock tray 1.40 m width dim ABOVE the tray in the open aisle so it never touches the camera
    dim_h(
        svg,
        tx(tc[0] - tw / 2),
        tx(tc[0] + tw / 2),
        ty(tc[1] + td / 2 + 0.16),
        f"{tw:.2f} m",
        text_y=ty(tc[1] + td / 2 + 0.16) - 8,
    )
    dim_v(
        svg,
        tx(tc[0] + tw / 2 + 0.12),
        ty(tc[1] + td / 2),
        ty(tc[1] - td / 2),
        f"{td:.2f} m",
        text_x=tx(tc[0] + tw / 2 + 0.12) + 8,
    )

    axis_triad(svg, 672, 680, "+X", "+Y", length=24)

    # ---------------------------------------------------------------- front elevation (XZ)
    xs = 94.0
    zs = 235.0
    ex = 1002.0
    floor_y = 516.0

    def ex_(x_m: float) -> float:
        return ex + x_m * xs

    def ez(z_m: float) -> float:
        return floor_y - z_m * zs

    # Ground line, hatching, and world-Z ruler
    ruler_x = 816.0
    svg.line(ruler_x, ez(0), 1138, ez(0), stroke=LINE, sw=1.8)
    for i in range(13):
        hx = ruler_x + 12 + i * 25
        svg.line(hx, ez(0), hx - 7, ez(-0.055), stroke="#b7c6cb", sw=0.9)
    svg.line(ruler_x, ez(0), ruler_x, ez(1.25), stroke="#9fb3ba", sw=1.0)
    for z_m in (0.0, 0.25, 0.50, 0.75, 1.00, 1.25):
        svg.line(ruler_x - 4, ez(z_m), ruler_x + 4, ez(z_m), stroke="#9fb3ba", sw=1.0)
        svg.text(
            ruler_x - 8,
            ez(z_m) + 3.5,
            f"{z_m:.2f}",
            size=9.5,
            fill=MUTED,
            weight="500",
            anchor="end",
        )
    svg.text(ruler_x - 8, ez(1.32), "z (m)", size=9.5, fill=MUTED, weight="600", anchor="end")
    svg.text(1138, ez(0) + 24, "floor", size=10, fill=MUTED, weight="600", anchor="end")

    # Background (y_world = +0.55..+1.45): shelf slab (z = 0.71..0.75) and dividers (z = 0.75..1.17)
    shelf_top_z = wz
    shelf_bot_z = wz - support_t
    div_top_z = wz + divider_h
    svg.rect(
        ex_(-width / 2),
        ez(div_top_z),
        width * xs,
        divider_h * zs,
        fill="#f2f6f7",
        stroke="#b7c6cb",
        sw=1.0,
        opacity=0.85,
    )
    for x in shelf["divider_x_m"].values():
        svg.line(ex_(x), ez(shelf_top_z), ex_(x), ez(div_top_z), stroke="#9fb3ba", sw=1.1)
    svg.rect(
        ex_(-width / 2),
        ez(shelf_top_z),
        width * xs,
        support_t * zs,
        fill=FILL_SHELF,
        stroke=TEAL,
        sw=1.2,
        rx=2,
    )
    svg.text(ex_(0), ez(div_top_z) - 10, "shelf", size=11, fill=INK, weight="700", anchor="middle")

    # Foreground (y_world = -0.80): pedestal + pad, discard box, and stock tray at TRUE x & z
    pad_x = sc[0]
    pad_w = station["pad_size_xyz_m"][0]
    pad_t = station["pad_size_xyz_m"][2]
    ped_w = station["pedestal_size_xyz_m"][0]
    ped_h = station["pedestal_size_xyz_m"][2]
    pad_top_z = wz + sc[2]
    pad_bot_z = pad_top_z - pad_t

    # Pedestal (z = 0.00..0.71) flush under pad (z = 0.71..0.75)
    svg.rect(
        ex_(pad_x - ped_w / 2),
        ez(ped_h),
        ped_w * xs,
        ped_h * zs,
        fill="#dce4e8",
        stroke="#8d9fa8",
        sw=1.1,
        rx=2,
    )
    svg.rect(
        ex_(pad_x - pad_w / 2),
        ez(pad_top_z),
        pad_w * xs,
        pad_t * zs,
        fill=FILL_PRODUCT,
        stroke=TEAL,
        sw=1.4,
        rx=2,
    )

    # Discard box at TRUE x = -1.48 (-1.66..-1.30), z = 0.00..0.18
    box_x = bc[0]
    box_h = box["outer_size_xyz_m"][2]
    box_wall = box["wall_thickness_m"]
    box_floor = box_h - box["inner_depth_m"]
    box_top_z = wz + bc[2]
    box_bot_z = box_top_z - box_h
    svg.rect(
        ex_(box_x - box_w / 2),
        ez(box_bot_z + box_floor),
        box_w * xs,
        box_floor * zs,
        fill="#cfd8dc",
        stroke=LINE,
        sw=1.1,
    )
    svg.rect(
        ex_(box_x - box_w / 2),
        ez(box_top_z),
        box_wall * xs,
        box_h * zs,
        fill="#cfd8dc",
        stroke=LINE,
        sw=1.1,
    )
    svg.rect(
        ex_(box_x + box_w / 2 - box_wall),
        ez(box_top_z),
        box_wall * xs,
        box_h * zs,
        fill="#cfd8dc",
        stroke=LINE,
        sw=1.1,
    )

    # Stock tray at TRUE x = 0 (-0.70..+0.70), z = 0.53..0.57
    tray_t = tray["thickness_m"]
    tray_top_z = wz + tc[2] + tray_t / 2
    svg.rect(
        ex_(tc[0] - tw / 2),
        ez(tray_top_z),
        tw * xs,
        tray_t * zs,
        fill=FILL_TRAY,
        stroke=TEAL,
        sw=1.4,
        rx=2,
    )

    # Elevation labels (placed cleanly in open whitespace)
    svg.label(
        ex_(pad_x + pad_w / 2), ez(pad_bot_z + pad_t / 2), "inspection pad", dx=18, dy=18, size=10
    )
    svg.text(
        ex_(tc[0]),
        ez(tray_top_z - tray_t) + 18,
        "stock tray",
        size=10.5,
        fill=TEAL,
        weight="700",
        anchor="middle",
    )
    svg.text(
        ex_(box_x), ez(0) + 24, "discard box", size=10, fill=INK, weight="700", anchor="middle"
    )

    axis_triad(svg, 1086, 492, "+X", "+Z", length=22)

    # Properly two-column aligned height table
    svg.line(784, 560, 1136, 560, stroke="#d4e4df", sw=1.0)
    svg.text(784, 582, "WORLD HEIGHTS", size=10, fill=TEAL, weight="700")
    height_rows = [
        ("Shelf + pad top", f"{shelf_top_z:.2f} m"),
        ("Divider top", f"{div_top_z:.2f} m"),
        ("Stock tray top", f"{tray_top_z:.2f} m"),
        ("Discard box rim", f"{box_top_z:.2f} m"),
        ("Wrist cam / tool0", f"({wrist_off[0]:.2f}, {wrist_off[1]:.2f}, {wrist_off[2]:.2f}) m"),
    ]
    hy = 606
    for label_txt, val_txt in height_rows:
        svg.text(784, hy, label_txt, size=10.5, fill=INK, weight="600")
        svg.text(1136, hy, val_txt, size=10.5, fill=MUTED, weight="500", anchor="end")
        hy += 22

    _ = catalog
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

    sx0, sy0, sz0 = workcell_pose[0], workcell_pose[1], workcell_pose[2]
    width = shelf["width_m"]
    depth = shelf["depth_m"]
    tc = tray["center_xyz_m"]

    svg = Svg(1200, 700, "Workcell and robot plan layout")
    header(
        svg,
        "Combined plan: robot behind the shelf",
        f"World frame · rail_base at the origin · shelf at workcell_pose ({sx0:.2f}, {sy0:.2f}, {sz0:.2f}) m",
    )

    card(svg, 40, 106, 770, 560, "Plan view")
    card(svg, 830, 106, 330, 560, "Key dimensions")

    s = 140.0
    ox, oy = 425.0, 412.0

    def wx(x_m: float) -> float:
        return ox + x_m * s

    def wy(y_m: float) -> float:
        return oy - y_m * s

    # 1. Very light world grid clipped inside the plot region
    for g in range(-2, 3):
        svg.line(wx(g), wy(-1.60), wx(g), wy(1.65), stroke="#e8f0ee", sw=0.9)
    for g in range(-3, 4):
        svg.line(wx(-2.2), wy(g * 0.5), wx(2.2), wy(g * 0.5), stroke="#e8f0ee", sw=0.9)

    # 2. Dashed 1.30 m reach envelope circle
    svg.add(
        f'<circle cx="{wx(0):.2f}" cy="{wy(0):.2f}" r="{1.30 * s:.2f}" '
        f'fill="none" stroke="#9ecbc2" stroke-width="1.2" stroke-dasharray="6 4"/>'
    )

    # 3. Floor/workcell furniture: rail, shelf, stock tray, inspection pad, discard box, camera
    svg.rect(
        wx(-rail_box[0] / 2),
        wy(rail_box[1] / 2),
        rail_box[0] * s,
        rail_box[1] * s,
        fill=FILL_RAIL,
        stroke="#9fb3ba",
        sw=1.2,
        rx=5,
    )
    svg.line(
        wx(-rail_box[0] / 2 + 0.08),
        wy(0),
        wx(rail_box[0] / 2 - 0.08),
        wy(0),
        stroke="#b7c6cb",
        sw=1.0,
        dash="5 4",
    )
    badge_text(
        svg,
        wx(-1.62),
        wy(0),
        "rail",
        fill=FILL_RAIL,
        stroke="none",
        text_fill=MUTED,
        size=10.5,
        weight="600",
        pad_x=6,
        pad_y=2,
    )

    # Shelf, dividers, and front retainer
    svg.rect(
        wx(sx0 - width / 2),
        wy(sy0 + depth),
        width * s,
        depth * s,
        fill=FILL_SHELF,
        stroke=TEAL,
        sw=1.6,
        rx=4,
    )
    for x in shelf["divider_x_m"].values():
        svg.rect(
            wx(sx0 + x - shelf["divider_thickness_m"] / 2),
            wy(sy0 + depth),
            shelf["divider_thickness_m"] * s,
            depth * s,
            fill="#c8d2d9",
            stroke=LINE,
            sw=0.75,
        )
    svg.rect(
        wx(sx0 - width / 2),
        wy(sy0 + depth),
        width * s,
        shelf["front_retainer_depth_m"] * s,
        fill=FILL_RETAINER,
    )
    for name, lane in geom["lanes"].items():
        svg.text(
            wx(lane["center_x_m"]),
            wy(sy0 + depth - 0.16),
            name.replace("lane_", "L"),
            size=10.5,
            fill=TEAL,
            weight="700",
            anchor="middle",
        )
    badge_text(
        svg,
        wx(sx0),
        wy(sy0 + 0.30),
        "shelf · six lanes",
        fill="#ffffff",
        stroke="#c7dad4",
        text_fill=INK,
        size=11,
    )
    svg.text(
        wx(sx0),
        wy(sy0 + depth) - 12,
        "customer face",
        size=10.5,
        fill=MUTED,
        weight="600",
        anchor="middle",
    )

    # Stock tray
    tray_wx = sx0 + tc[0]
    tray_wy = sy0 + tc[1]
    svg.rect(
        wx(tray_wx - tray["width_m"] / 2),
        wy(tray_wy + tray["depth_m"] / 2),
        tray["width_m"] * s,
        tray["depth_m"] * s,
        fill=FILL_TRAY,
        stroke=TEAL,
        sw=1.6,
        rx=5,
    )
    svg.text(
        wx(tray_wx),
        wy(tray_wy) + 4,
        "stock tray",
        size=11.5,
        fill=TEAL,
        weight="700",
        anchor="middle",
    )

    # Inspection pad and discard box
    sc = station["pad_center_xyz_m"]
    pad_r = station["pad_size_xyz_m"][0] / 2
    station_wx = sx0 + sc[0]
    station_wy = sy0 + sc[1]
    svg.circle(wx(station_wx), wy(station_wy), pad_r * s, fill=FILL_PRODUCT, stroke=TEAL, sw=1.6)
    svg.label(
        wx(station_wx), wy(station_wy) - pad_r * s, "inspection pad", dx=-10, dy=-34, size=10.5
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
        sw=1.6,
        rx=4,
    )
    svg.text(
        wx(box_wx),
        wy(box_wy - box_d / 2) + 18,
        "discard box",
        size=10.5,
        fill=INK,
        weight="700",
        anchor="middle",
    )

    # Overhead camera
    cam_wx = sx0 + cam[0]
    cam_wy = sy0 + cam[1]
    svg.circle(wx(cam_wx), wy(cam_wy), 6.5, fill=TEAL, stroke="#ffffff", sw=1.5)
    svg.text(
        wx(cam_wx),
        wy(cam_wy) + 22,
        "overhead camera",
        size=10.5,
        fill=TEAL,
        weight="700",
        anchor="middle",
    )

    # 4. Carriage ON TOP OF rail
    svg.rect(
        wx(-carriage_box[0] / 2),
        wy(carriage_box[1] / 2),
        carriage_box[0] * s,
        carriage_box[1] * s,
        fill=TEAL_SOFT,
        stroke=TEAL,
        sw=1.5,
        rx=5,
    )

    # 5. Articulated arm ON TOP OF carriage (proper top-down z-order!)
    arm_pts = [(0.0, 0.0), (0.30, 0.22), (0.10, 0.42), (0.05, 0.47)]
    link(
        svg,
        wx(arm_pts[0][0]),
        wy(arm_pts[0][1]),
        wx(arm_pts[1][0]),
        wy(arm_pts[1][1]),
        width=11,
        fill="#eef3f5",
        edge="#7f959e",
    )
    link(
        svg,
        wx(arm_pts[1][0]),
        wy(arm_pts[1][1]),
        wx(arm_pts[2][0]),
        wy(arm_pts[2][1]),
        width=9,
        fill="#eef3f5",
        edge="#7f959e",
    )
    link(
        svg,
        wx(arm_pts[2][0]),
        wy(arm_pts[2][1]),
        wx(arm_pts[3][0]),
        wy(arm_pts[3][1]),
        width=7,
        fill="#cfd8dc",
        edge="#6f8089",
    )
    # Small top-down orange jaws at tool tip
    gx_tip, gy_tip = wx(arm_pts[3][0]), wy(arm_pts[3][1])
    svg.line(gx_tip - 5, gy_tip, gx_tip - 8, gy_tip - 7, stroke=ORANGE, sw=2.6, cap="round")
    svg.line(gx_tip + 3, gy_tip - 2, gx_tip, gy_tip - 9, stroke=ORANGE, sw=2.6, cap="round")
    for idx, (ax_m, ay_m) in enumerate(arm_pts[:3]):
        robot_joint(svg, wx(ax_m), wy(ay_m), r=(7.0 if idx == 0 else 5.2))

    # 6. Callouts (on top of everything, zero crossings)
    svg.label(wx(0), wy(0), "rail_base / world origin", dx=-62, dy=-44, size=10.5)
    svg.label(
        wx(carriage_box[0] / 2 - 0.04),
        wy(-carriage_box[1] / 2 + 0.04),
        "carriage",
        dx=38,
        dy=26,
        size=10.5,
    )

    axis_triad(svg, 732, 626, "+X", "+Y", length=24)

    # Right-hand dimension panel
    cam_y_str = f"y = −{abs(cam_wy):.2f} m" if cam_wy < 0 else f"y = {cam_wy:.2f} m"
    rows = [
        (FILL_RAIL, "Rail span", f"{rail_box[0]:.2f} m"),
        (FILL_SHELF, "Shelf", f"{width:.2f} × {depth:.2f} m"),
        (FILL_TRAY, "Stock tray", f"{tray['width_m']:.2f} × {tray['depth_m']:.2f} m"),
        (FILL_PRODUCT, "Inspection pad", f"Ø {pad_r * 2:.2f} m"),
        (FILL_TRAY, "Discard box", f"{box_w:.2f} × {box_d:.2f} m"),
        (TEAL, "Camera mast", cam_y_str),
        (TEAL_SOFT, "UR10e reach", "R = 1.30 m"),
    ]
    y = 166
    for fill, label_txt, value in rows:
        svg.rect(862, y - 10, 12, 12, fill=fill, stroke="#9fb3ba", sw=0.8, rx=3)
        svg.text(884, y, label_txt, size=11, fill=INK, weight="600")
        svg.text(1126, y, value, size=11, fill=MUTED, weight="500", anchor="end")
        y += 32

    svg.line(862, 404, 1126, 404, stroke="#d4e4df", sw=1.0)
    svg.text(862, 432, "FRAME", size=10.5, fill=TEAL, weight="700")
    for i, line_txt in enumerate(
        (
            "rail_base at the world origin",
            f"shelf at ({sx0:.2f}, {sy0:.2f}, {sz0:.2f}) m",
            "+Y points toward the customer",
            "the arm works from the rear (−Y)",
            "dashed circle: 1.30 m reach",
        )
    ):
        svg.text(862, 458 + i * 21, line_txt, size=10.5, fill=MUTED, weight="500")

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

    svg = Svg(1200, 650, "Lane cross-section schematic")
    header(
        svg,
        "Lane cross-section: incline, retainer, settled product",
        "Dimensions from workcell_geometry.yaml and product_collision_catalog.yaml · settled large bottle",
    )

    # Equal-height cards!
    card(svg, 40, 106, 780, 514, "Section (1:1 scale)")
    card(svg, 840, 106, 320, 514, "Dimensions")

    # Isotropic 1:1 scale so angles, rollers, and bottle corners are geometrically exact
    s = 630.0
    ox, oy = 148.0, 524.0

    def sx(y_m: float) -> float:
        return ox + y_m * s

    def sz(z_m: float) -> float:
        return oy - z_m * s

    y0, z0 = 0.0, rear_z
    y1, z1 = bed_datum, 0.0
    # Upward normal to bed: (sin(incline), cos(incline)); downward normal into slab: (-sin, -cos)
    nx = math.sin(incline)
    nz = math.cos(incline)

    # Horizontal z = 0 datum line from rear to retainer face (anchors 0.059 m rise and 4.0° angle)
    svg.line(sx(0) - 24, sz(0), sx(bed_datum), sz(0), stroke="#b7c6cb", sw=1.0, dash="4 4")

    # Support slab (true perpendicular rectangle, flush with retainer face)
    svg.poly(
        [
            (sx(y0), sz(z0)),
            (sx(y1), sz(z1)),
            (sx(y1 - support * nx), sz(z1 - support * nz)),
            (sx(y0 - support * nx), sz(z0 - support * nz)),
        ],
        fill=FILL_SHELF,
        stroke=LINE,
        sw=1.3,
    )

    # Rollers (true circles tangent to top surface)
    roller_centers: list[tuple[float, float]] = []
    count = int(depth / roller_pitch)
    for i in range(count):
        yd = (i + 0.5) * roller_pitch
        if yd > bed_datum - roller_r:
            break
        z_surface = (bed_datum - yd) * math.tan(incline)
        cx = sx(yd - roller_r * nx)
        cy = sz(z_surface - roller_r * nz)
        roller_centers.append((cx, cy))
        svg.circle(cx, cy, roller_r * s, fill="#cfd8dc", stroke="#7f919b", sw=0.9)

    # Front retainer
    svg.rect(
        sx(bed_datum),
        sz(retainer_h),
        retainer_d * s,
        retainer_h * s,
        fill=FILL_RETAINER,
        stroke=LINE,
        sw=1.2,
        rx=2,
    )

    # Divider height reference line
    svg.line(sx(0.0), sz(divider_h), sx(depth), sz(divider_h), stroke=MUTED, sw=1.0, dash="6 5")
    svg.text(
        sx(0.02),
        sz(divider_h) - 8,
        f"divider height {divider_h:.2f} m",
        size=10.5,
        fill=MUTED,
        weight="600",
    )

    # Settled large bottle, tilted with the bed and resting against the retainer
    contact_y = bed_datum
    base_center_y = contact_y - bottle_r * math.cos(incline)
    base_center_z = bottle_r * math.sin(incline)
    along_y = math.cos(incline)
    along_z = -math.sin(incline)
    corners = []
    for a in (-bottle_r, bottle_r):
        for b in (0.0, bottle_h):
            yy = base_center_y + a * along_y + b * nx
            zz = base_center_z + a * along_z + b * nz
            corners.append((sx(yy), sz(zz)))
    ordered = [corners[0], corners[1], corners[3], corners[2]]
    svg.poly(ordered, fill=FILL_PRODUCT, stroke=TEAL, sw=2.0)

    # Label band on the bottle
    band = []
    for b in (0.10, 0.19):
        for a in (-bottle_r * 0.90, bottle_r * 0.90):
            yy = base_center_y + a * along_y + b * nx
            zz = base_center_z + a * along_z + b * nz
            band.append((sx(yy), sz(zz)))
    svg.poly([band[0], band[2], band[3], band[1]], fill="#f7fcfb", stroke="none")

    # Clean 4.0° angle arc at rear lip between horizontal reference and bed surface
    ref_len = 138.0
    rx0, rz0 = sx(y0), sz(z0)
    svg.line(rx0, rz0, rx0 + ref_len, rz0, stroke=MUTED, sw=0.9, dash="4 3")
    arc_r = 122.0
    svg.add(
        f'<path d="M {rx0 + arc_r:.2f} {rz0:.2f} A {arc_r:.2f} {arc_r:.2f} 0 0 1 '
        f'{rx0 + arc_r * math.cos(incline):.2f} {rz0 + arc_r * math.sin(incline):.2f}" '
        f'fill="none" stroke="{TEAL}" stroke-width="1.3"/>'
    )
    svg.text(rx0 + arc_r + 8, rz0 + 2, f"{incline_deg:.1f}°", size=10.5, fill=TEAL, weight="700")

    # Dimensions (normalized arrowheads, zero overlap!)
    dim_h(svg, sx(0), sx(depth), 196, f"{depth:.2f} m", text_y=188)
    dim_v(svg, sx(0) - 22, sz(rear_z), sz(0), f"{rear_z:.3f} m", text_x=sx(0) - 30, anchor="end")
    dim_v(
        svg,
        sx(depth) + 18,
        sz(retainer_h),
        sz(0),
        f"{retainer_h:.2f} m",
        text_x=sx(depth) + 26,
        anchor="start",
    )
    bottle_top_z = base_center_z + bottle_h * nz
    svg.line(
        sx(0.64),
        sz(bottle_top_z),
        sx(base_center_y - bottle_r * along_y + bottle_h * nx),
        sz(bottle_top_z),
        stroke="#c4d3d8",
        sw=0.9,
        dash="3 3",
    )
    dim_v(
        svg,
        sx(0.64),
        sz(bottle_top_z),
        sz(base_center_z),
        f"{bottle_h:.3f} m",
        text_x=sx(0.64) - 8,
        anchor="end",
    )

    # Callouts (placed cleanly in open space, zero crossings!)
    bottle_anchor_y = base_center_y - bottle_r * along_y + bottle_h * 0.88 * nx
    bottle_anchor_z = base_center_z - bottle_r * along_z + bottle_h * 0.88 * nz
    svg.label(
        sx(bottle_anchor_y),
        sz(bottle_anchor_z),
        "large bottle",
        dx=-44,
        dy=-36,
        size=11,
    )
    svg.label(
        sx(bed_datum + retainer_d / 2),
        sz(retainer_h),
        "retainer",
        dx=22,
        dy=-34,
        size=10.5,
    )
    svg.label(
        sx(contact_y),
        sz(0),
        "retainer face (z = 0)",
        dx=-36,
        dy=56,
        size=10.5,
    )
    mid_roller = roller_centers[5]
    svg.label(
        mid_roller[0],
        mid_roller[1],
        "rollers",
        dx=-26,
        dy=62,
        size=10.5,
    )

    # Right-hand Dimensions panel
    rows = [
        (FILL_SHELF, "Lane depth", f"{depth:.2f} m"),
        (FILL_PRODUCT, "Incline", f"{incline_deg:.1f}°"),
        (FILL_ARM, "Rear rise", f"{rear_z:.3f} m"),
        (FILL_RETAINER, "Retainer", f"{retainer_d:.2f} × {retainer_h:.2f} m"),
        (FILL_PRODUCT, "Large bottle", f"Ø {bottle_r * 2:.3f} × {bottle_h:.3f} m"),
        (FILL_PRODUCT, "Lean past rail", f"{lean:.3f} m"),
        (FILL_TRAY, "Rollers", f"Ø {roller_r * 2:.3f} m · pitch {roller_pitch:.3f} m"),
        (FILL_SHELF, "Divider height", f"{divider_h:.2f} m"),
    ]
    y = 166
    for fill, label_txt, value in rows:
        svg.rect(864, y - 10, 12, 12, fill=fill, stroke="#9fb3ba", sw=0.8, rx=3)
        svg.text(886, y, label_txt, size=10.5, fill=INK, weight="600")
        svg.text(1136, y, value, size=10.5, fill=MUTED, weight="500", anchor="end")
        y += 32

    svg.line(864, 444, 1136, 444, stroke="#d4e4df", sw=1.0)
    svg.text(864, 470, "NOTES", size=10, fill=TEAL, weight="700")
    svg.text(864, 494, "The rollers are visual.", size=10, fill=MUTED, weight="500")
    svg.text(
        864, 514, "The collision surface is the inclined plane.", size=10, fill=MUTED, weight="500"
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
