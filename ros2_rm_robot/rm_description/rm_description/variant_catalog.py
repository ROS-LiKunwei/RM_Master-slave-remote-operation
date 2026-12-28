# Copyright 2026 realman-robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Canonical robot descriptions exposed by rm_description launch files."""
from dataclasses import dataclass
import re
from typing import Dict, Tuple

XacroMappings = Tuple[Tuple[str, str], ...]

@dataclass(frozen=True)
class DescriptionModel:
    """Files and fixed xacro inputs for one supported robot model."""

    model_file: str
    rviz_file: str
    xacro_mappings: XacroMappings = ()
    dual_arm: bool = False

# Each complete arm_type selects its model file and fixed xacro inputs.
DESCRIPTION_MODELS: Dict[str, DescriptionModel] = {
    "63_iii-6fb": DescriptionModel(
        "rml_63.urdf.xacro",
        "rm_63.rviz",
        (("link6_type", "Link6_6fb"), ("base_type", "base_link_III")),
    ),
}

MODEL_FORMATS = ("auto", "stl")
DAE_MODELS = {}
_ARM_TYPE_ALIASES = {
    "63iii6fb": "63_iii-6fb",
    "rml63iii6fb": "63_iii-6fb",
    "rm63iii6fb": "63_iii-6fb",
}


def normalize_arm_type(arm_type: str, controller_version: int = 3) -> str:
    """Normalize a complete selector and reject unsupported end-link versions."""
    if controller_version not in (3, 4):
        raise ValueError("controller_version must be 3 or 4.")
    if not isinstance(arm_type, str) or not arm_type.strip():
        raise ValueError("arm_type must be a non-empty string.")
    token = re.sub(r"[\s_-]+", "", arm_type.strip().casefold())
    if controller_version == 4:
        # Fourth-generation 6F names reuse the existing integrated-force models.
        token = re.sub(r"6f(v?)$", r"6fb\1", token)
    normalized = _ARM_TYPE_ALIASES.get(token)
    if normalized not in DESCRIPTION_MODELS:
        raise ValueError(
            f"Unsupported arm_type='{arm_type}'. Valid values: "
            + ", ".join(DESCRIPTION_MODELS)
        )
    return normalized


def resolve_model(arm_type: str, model: str = "auto") -> DescriptionModel:
    """Resolve one selector or raise an error suitable for launch output."""
    arm_type = normalize_arm_type(arm_type)
    model = model.strip().casefold()
    if model not in MODEL_FORMATS:
        raise ValueError(
            f"Unsupported model='{model}'. "
            f"Valid values: {', '.join(MODEL_FORMATS)}."
        )
    use_dae = model == "dae" or (model == "auto" and arm_type in DAE_MODELS)
    catalog = DAE_MODELS if use_dae else DESCRIPTION_MODELS
    try:
        return catalog[arm_type]
    except KeyError as exc:
        raise ValueError(
            f"No {model.upper()} model for arm_type='{arm_type}'. "
            f"Valid arm_type values: {', '.join(catalog)}."
        ) from exc


def resolve_gazebo_model(arm_type: str, model: str = "auto") -> str:
    """Use available DAE visuals with the existing simulation skeleton."""
    arm_type = normalize_arm_type(arm_type)
    resolve_model(arm_type, model)
    model = model.strip().casefold()
    return "dae" if model != "stl" and arm_type in DAE_MODELS else "stl"


def apply_visual_model(robot_description: str, arm_type: str, model: str = "auto") -> str:
    """Replace visuals only; preserve the caller's joints, collisions and physics."""
    if resolve_gazebo_model(arm_type, model) == "stl":
        return robot_description

    from copy import deepcopy
    from pathlib import Path
    import xml.etree.ElementTree as ET

    from ament_index_python.packages import get_package_share_directory
    import xacro

    spec = resolve_model(arm_type, "dae")
    source = Path(get_package_share_directory("rm_description")) / "urdf" / spec.model_file
    visuals = ET.fromstring(xacro.process_file(str(source)).toxml())
    robot = ET.fromstring(robot_description)
    links = {link.get("name"): link for link in robot.findall("link")}
    replaced = set()

    for source_link in visuals.findall("link"):
        if not source_link.findall("visual"):
            continue
        name = source_link.get("name")
        if name not in links:
            raise ValueError(f"DAE visual link '{name}' is missing from arm_type='{arm_type}'.")
        target = links[name]
        for visual in target.findall("visual"):
            target.remove(visual)
        for visual in source_link.findall("visual"):
            visual = deepcopy(visual)
            for mesh in visual.findall("geometry/mesh"):
                filename = mesh.get("filename", "")
                if filename.startswith("package://"):
                    package, relative = filename[len("package://"):].split("/", 1)
                    mesh.set("filename", (Path(get_package_share_directory(package)) / relative).as_uri())
            target.append(visual)
        replaced.add(name)

    # Gazebo's solid-color override hides the materials stored inside DAE.
    for gazebo in robot.findall("gazebo"):
        if gazebo.get("reference") in replaced:
            for material in gazebo.findall("material"):
                gazebo.remove(material)
    return ET.tostring(robot, encoding="unicode")
