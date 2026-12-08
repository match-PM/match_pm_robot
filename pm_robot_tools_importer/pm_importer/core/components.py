"""Registry of the component categories: where they live and how they are shown.

All repository specific knowledge (file names, bringup keys incl. their historic
spelling, link names used by the viewer) is collected here.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from .repo import RepoPaths


@dataclass(frozen=True)
class ViewSpec:
    """Which part of the robot is rendered for a category."""
    root: str                                   # all poses are expressed in this link
    links: tuple[str, ...] | None = None        # explicit links; None = whole subtree of root
    exclude_prefixes: tuple[str, ...] = ()
    highlight: tuple[str, ...] = ()             # links of the selected component
    secondary: tuple[str, ...] = ()             # second highlight colour (e.g. tips, jaw 2)
    frames: tuple[str, ...] = ()                # coordinate frames drawn as axes
    context_opacity: float = 1.0
    camera: tuple[float, float, float] = (1.0, 1.0, 1.0)  # direction from target to camera


TOOL_ROOT = "Gripper_Rot_Plate"
FROM_BELOW = (1.0, -1.0, -0.45)  # tools hang below the tool changer

# ---------------------------------------------------------------- bringup keys
TOOLS = "pm_robot_tools"
VACUUM = "pm_robot_vacuum_tools"
GRIPPER_1 = "pm_robot_tool_parallel_gripper_1_jaw"
GRIPPER_2 = "pm_robot_tool_parallel_gripper_2_jaws"


@dataclass(frozen=True)
class GripperKind:
    key: str                 # '1_jaw' / '2_jaws'
    label: str
    config_name: str
    bringup_key: str
    xacro_dir: str
    view: ViewSpec

    def config(self, repo: RepoPaths) -> Path:
        return repo.config(self.config_name)


_GRIPPER_VIEW = ViewSpec(
    root=TOOL_ROOT,
    highlight=("Tool_Parallel_Gripper_Jaw_1_attachment",),
    secondary=("Tool_Parallel_Gripper_Jaw_2_attachment",),
    frames=("PM_Robot_Tool_TCP", "Tool_Parallel_Gripper_Jaw_1_Point", "Tool_Parallel_Gripper_Jaw_2_Point"),
    camera=FROM_BELOW,
)

GRIPPERS = {
    "1_jaw": GripperKind("1_jaw", "Parallel gripper (1 jaw)", "parallel_gripper_1_jaw.yaml", GRIPPER_1,
                         "Parallel_Gripper_1_Jaw", _GRIPPER_VIEW),
    "2_jaws": GripperKind("2_jaws", "Parallel gripper (2 jaws)", "parallel_gripper_2_jaw.yaml", GRIPPER_2,
                          "Parallel_Gripper_2_Jaws", _GRIPPER_VIEW),
}

VACUUM_VIEW = ViewSpec(
    root=TOOL_ROOT,
    highlight=("PM_Robot_Vacuum_Tool",),
    secondary=("PM_Robot_Vacuum_Tool_Tip",),
    frames=("PM_Robot_Tool_TCP",),
    camera=FROM_BELOW,
)


def vacuum_config(repo: RepoPaths) -> Path:
    return repo.config("schunk_vacuum_tools.yaml")


def vacuum_mesh_dir(repo: RepoPaths) -> Path:
    return repo.meshes / "Tools" / "Schunk_Vacuum_Tools"


# ---------------------------------------------------------------------- chucks
@dataclass(frozen=True)
class ChuckKind:
    key: str
    label: str
    config: Callable[[RepoPaths], Path]
    mesh_dir: Callable[[RepoPaths], Path]
    bringup_section: str
    bringup_list: str
    use_key: str
    enable_key: str | None
    spawn_prefixes: tuple[str, ...]
    view: ViewSpec
    needs_smarpod: bool = False


CHUCKS = {
    "gonio_left": ChuckKind(
        "gonio_left", "Gonio left chuck",
        lambda r: r.config("gonio_left_chuck_config.yaml"),
        lambda r: r.meshes / "Gonio_Left" / "Gonio_Left_Chucks",
        "pm_robot_gonio_left", "availabe_chucks", "use_chuck", "with_Gonio_Left",
        ("spawn_1_offset_from_gonio",),
        ViewSpec(root="Gonio_Left_Base", exclude_prefixes=("UV_",), highlight=("Gonio_Left_Chuck",),
                 frames=("Gonio_Left_Chuck_Origin", "Gonio_Left_Part_Origin")),
    ),
    "gonio_right": ChuckKind(
        "gonio_right", "Gonio right chuck",
        lambda r: r.config("gonio_right_chuck_config.yaml"),
        lambda r: r.meshes / "Gonio_Right" / "Gonio_Right_Chucks",
        "pm_robot_gonio_right", "availabe_chucks", "use_chuck", "with_Gonio_Right",
        ("spawn_1_offset_from_gonio", "spawn_2_offset_from_gonio"),
        ViewSpec(root="Gonio_Base_Right", highlight=("Gonio_Right_Chuck",),
                 frames=("Gonio_Right_Chuck_Origin", "Gonio_Right_Part_1_Origin", "Gonio_Right_Part_2_Origin")),
    ),
    "smarpod": ChuckKind(
        "smarpod", "Smarpod chuck",
        lambda r: r.smarpod_chucks_config,
        lambda r: r.smarpod_chucks_meshes,
        "pm_smparpod_station", "availabe_chucks", "use_chuck", "with_smarpod_station",
        ("spawn_offset_from_chuck",),
        ViewSpec(root="Smarpod_Station_Base", highlight=("smarpod_chuck",), secondary=("smarpod_chuck_center",),
                 frames=("Smarpod_Part_Spawn", "Smarpod_Part_Spawn_Center")),
        needs_smarpod=True,
    ),
    "smarpod_center": ChuckKind(
        "smarpod_center", "Smarpod center chuck",
        lambda r: r.smarpod_chucks_center_config,
        lambda r: r.smarpod_chucks_center_meshes,
        "pm_smparpod_station", "available_chucks_center", "use_chuck_center", "with_smarpod_station",
        ("spawn_offset_from_chuck",),
        ViewSpec(root="Smarpod_Station_Base", highlight=("smarpod_chuck_center",), secondary=("smarpod_chuck",),
                 frames=("Smarpod_Part_Spawn", "Smarpod_Part_Spawn_Center")),
        needs_smarpod=True,
    ),
}

# -------------------------------------------------------- dispenser + confocal
@dataclass(frozen=True)
class DispenserKind:
    key: str            # '1K' / '2K'
    config_name: str
    bringup_section: str
    offset_key: str
    view: ViewSpec


DISPENSERS = {
    "1K": DispenserKind("1K", "1K_Dispenser_config.yaml", "pm_robot_1K_dispenser_tip", "1K_dispencer_tcp_offset",
                        ViewSpec(root="1K_Dispenser", highlight=("1K_Dispenser_Tip",), frames=("1K_Dispenser_TCP",))),
    "2K": DispenserKind("2K", "2K_Dispenser_config.yaml", "pm_robot_2K_dispenser_tip", "2K_dispencer_tcp_offset",
                        ViewSpec(root="2K_Dispenser_Cartridge", highlight=("2K_Dispenser_Tip",),
                                 frames=("2K_Dispenser_TCP",))),
}
DISPENSER_LIST_KEY = "availabe_dispenser_tips"


def dispenser_mesh_dir(repo: RepoPaths) -> Path:
    return repo.meshes / "Dispenser_Tips"


CONFOCAL_SECTION = "confocal_sensor_head"
CONFOCAL_LIST_KEY = "availabe_configs"
CONFOCAL_VIEW = ViewSpec(
    root="Z_Axis",
    links=("TCP_Confocal_Sensor_Top", "Gripper_Rot_Plate", "t_axis_toolchanger", "Laser_Toolhead_TCP",
           "Cam1_Toolhead_TCP"),
    highlight=("TCP_Confocal_Sensor_Top",),
    frames=("TCP_Confocal_Sensor_Top", "Gripper_Rot_Plate"),
    context_opacity=0.35,
)


def confocal_config(repo: RepoPaths) -> Path:
    return repo.config("distance_sensors.yaml")


def confocal_mesh_dir(repo: RepoPaths) -> Path:
    return repo.meshes / "distance_sensors"


# ------------------------------------------------------- selection mutators
def select_vacuum(bringup: dict, tool: str, tip: str) -> None:
    tools = bringup[TOOLS]
    tools[VACUUM].update(use_vacuum_tool=True, use_tool=tool, use_tip=tip)
    tools[GRIPPER_1]["use_paralell_gripper"] = False
    tools[GRIPPER_2]["use_paralell_gripper"] = False


def select_gripper(bringup: dict, kind: str, tool: str, jaw: str) -> None:
    tools = bringup[TOOLS]
    tools[VACUUM]["use_vacuum_tool"] = False
    for key in (GRIPPER_1, GRIPPER_2):
        tools[key]["use_paralell_gripper"] = key == GRIPPERS[kind].bringup_key
    tools[GRIPPERS[kind].bringup_key].update(use_tool=tool, use_jaw_type=jaw)


def select_chuck(bringup: dict, kind: str, chuck: str) -> None:
    spec = CHUCKS[kind]
    section = bringup[spec.bringup_section]
    if spec.enable_key:
        section[spec.enable_key] = True
    section[spec.use_key] = chuck


def select_dispenser_tip(bringup: dict, kind: str, tip: str) -> None:
    bringup[DISPENSERS[kind].bringup_section]["use_dispenser_tip"] = tip


def select_confocal(bringup: dict, config: str) -> None:
    bringup.setdefault("measuring_systems", {})["use_confocal_head"] = True
    bringup[CONFOCAL_SECTION]["use_config"] = config
