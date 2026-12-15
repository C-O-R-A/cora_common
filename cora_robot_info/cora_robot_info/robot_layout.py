import os
from typing import Any, Dict, List, Optional

import yaml
from pydantic.dataclasses import dataclass


@dataclass(frozen=True)
class Robot:
    name: str
    dof: int
    joint_library: Optional[str] = None


@dataclass(frozen=True)
class Frames:
    base: str
    planning_base: str
    end_effector: str
    extra: List[str]


@dataclass(frozen=True)
class RobotJoint:
    name: str
    type: str
    parent: str
    role: str


@dataclass(frozen=True)
class PlanningGroup:
    name: str
    joints: List[str]
    base: str
    tip: str


@dataclass(frozen=True)
class NamedState:
    name: str
    group: str
    positions_rad: Dict[str, float]


@dataclass(frozen=True)
class RobotLayout:
    schema_version: int
    robot: Robot
    frames: Frames
    joints: List[RobotJoint]
    planning_groups: List[PlanningGroup]
    named_states: List[NamedState]

    def planning_group(self, name: str) -> PlanningGroup:
        for group in self.planning_groups:
            if group.name == name:
                return group
        raise KeyError(f"Planning group '{name}' not found")

    def named_state(self, name: str) -> NamedState:
        for state in self.named_states:
            if state.name == name:
                return state
        raise KeyError(f"Named state '{name}' not found")

    @property
    def arm(self) -> PlanningGroup:
        return self.planning_group("arm")


def find_robot_layout(path: Optional[str] = None) -> str:
    candidates: List[str] = []

    if path:
        candidates.append(path)
        if os.path.isdir(path):
            candidates.append(os.path.join(path, "config", "robot_layout.yaml"))

    package_path = os.environ.get("CORA_CONFIGURATION_PACKAGE_PATH")
    if package_path:
        candidates.append(package_path)
        if os.path.isdir(package_path):
            candidates.append(os.path.join(package_path, "config", "robot_layout.yaml"))

    package_name = os.environ.get("CORA_CONFIGURATION_PACKAGE_NAME")
    if package_name:
        try:
            from ament_index_python.packages import get_package_share_directory

            share = get_package_share_directory(package_name)
            candidates.append(os.path.join(share, "config", "robot_layout.yaml"))
        except Exception:
            pass

    for candidate in candidates:
        if os.path.isfile(candidate):
            return candidate

    raise FileNotFoundError("Could not find robot_layout.yaml")


def _normalize(raw: Dict[str, Any]) -> Dict[str, Any]:
    planning_groups = []
    for entry in raw.get("planning_groups", []):
        if isinstance(entry, dict):
            sibling_values = {
                key: value for key, value in entry.items()
                if value is not None
            }
            name = next((key for key, value in entry.items() if value is None), None)
            if name is None:
                name = next(iter(sibling_values), None)
                if name is not None:
                    nested = sibling_values.pop(name)
                    sibling_values = nested if isinstance(nested, dict) else sibling_values
            if name is not None:
                planning_groups.append({"name": name, **sibling_values})

    named_states = []
    for name, values in raw.get("named_states", {}).items():
        named_states.append({"name": name, **values})

    return {
        **raw,
        "planning_groups": planning_groups,
        "named_states": named_states,
    }


def load_robot_layout(path: Optional[str] = None) -> RobotLayout:
    layout_path = find_robot_layout(path)
    with open(layout_path, "r", encoding="utf-8") as layout_file:
        raw = yaml.safe_load(layout_file)
    if not isinstance(raw, dict):
        raise ValueError(f"robot layout must contain a YAML mapping: {layout_path}")
    return RobotLayout(**_normalize(raw))
