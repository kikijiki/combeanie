# Copyright 2026 Matteo Bernacchia <dev@kikijiki.com>
#
# SPDX-License-Identifier: MIT

"""The tray confirm view's elevation is a launch argument (CMB-117 low-confirm experiment)."""
# The survey's confirm viewpoint used a hard-coded approach direction (0.45 m setback, 0.555 m
# height, about 51 deg above the tray) that no launch argument could change. The low-confirm
# experiment needs the shipped default untouched and the elevation selectable per run, so the
# pair is declared here and forwarded to tray_survey_node. Static: no simulator, no lease.

import importlib.util
import os
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import pytest

BRINGUP = Path(os.environ["RESTOCKER_BRINGUP_SOURCE_DIR"])
BASELINE_LAUNCH = BRINGUP / "launch" / "baseline.launch.py"

DEFAULTS = {
    "tray_confirm_approach_setback_m": "0.45",
    "tray_confirm_approach_height_m": "0.555",
}


@pytest.fixture(scope="module")
def baseline_description():
    spec = importlib.util.spec_from_file_location(
        "restocker_baseline_launch_confirm_view", BASELINE_LAUNCH
    )
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def _node(description, executable):
    matches = [
        entity
        for entity in description.entities
        if isinstance(entity, Node) and entity.node_executable == executable
    ]
    assert len(matches) == 1, f"expected exactly one {executable} node, got {len(matches)}"
    return matches[0]


def _declarations(description):
    return {
        entity.name: entity
        for entity in description.entities
        if isinstance(entity, DeclareLaunchArgument)
    }


def _parameters(description, executable):
    """Return name -> evaluated value for every parameter entry of one node."""
    node = _node(description, executable)
    context = LaunchContext()
    for declaration in _declarations(description).values():
        declaration.execute(context)
    values = {}
    for entry in node._Node__parameters:
        for key, value in entry.items():
            name = key[0].perform(context) if isinstance(key, tuple) else str(key)
            if isinstance(value, ParameterValue):
                value = value.evaluate(context)
            elif isinstance(value, tuple):
                value = "".join(part.perform(context) for part in value)
                try:
                    value = float(value)
                except ValueError:
                    pass
            values[name] = value
    assert values, "the tray survey node must carry parameters"
    return values


def test_the_shipped_approach_defaults_are_declared(baseline_description) -> None:
    declarations = _declarations(baseline_description)
    for name, expected in DEFAULTS.items():
        assert name in declarations, f"baseline must declare {name}"
        context = LaunchContext()
        declarations[name].execute(context)
        assert context.launch_configurations[name] == expected


def test_the_approach_is_forwarded_to_the_tray_survey(baseline_description) -> None:
    parameters = _parameters(baseline_description, "tray_survey_node")
    assert parameters.get("confirm_approach_setback_m") == pytest.approx(0.45)
    assert parameters.get("confirm_approach_height_m") == pytest.approx(0.555)
