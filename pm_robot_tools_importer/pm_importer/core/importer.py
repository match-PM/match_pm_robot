"""Plans the import of new components as ChangeSets (no Qt, no ROS).

Every ``plan_*`` method validates its input and returns a ChangeSet that

* copies the STL files into the mesh folder the xacro loads them from,
* adds the entry to the component config file (text insertion, rest untouched),
* adds the name to the 'available' list in the repo bringup file and, if configured,
  in the real-hardware bringup file,
* creates a minimal calibration frame file where the robot needs one (tips, jaws).

Nothing is written before ``ChangeSet.apply()``.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

from ruamel.yaml.comments import CommentedMap, CommentedSeq

from . import components as C
from .calibration_template import minimal_calibration_frames
from .catalog import Catalog, load_yaml
from .changeset import ChangeSet, FileCopy, NewFile, TextEdit
from .inertia import Inertial
from .mesh_check import inspect_stl
from .repo import RepoPaths
from .yaml_io import fmt_num, insert_nested, insert_top_level, roundtrip_edit

NAME_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_]*$")
UNITY_NOTE = ("Unity: regenerate pm_robot_unity.urdf / manifest with "
              "pm_robot_description/urdf/generate_unity_urdf.py on a machine with ROS.")


class ImportValidationError(ValueError):
    pass


# --------------------------------------------------------------------- specs
@dataclass
class Offsets:
    x: float = 0.0   # metres
    y: float = 0.0
    z: float = 0.0
    rx: float = 0.0  # degrees
    ry: float = 0.0
    rz: float = 0.0


@dataclass
class MeshSource:
    visual: Path
    collision: Path | None = None
    scale: float = 1.0               # 0.001 if the STL was exported in mm
    target_name: str | None = None   # file name in the repo, default: source name

    @property
    def visual_name(self) -> str:
        return self.target_name or Path(self.visual).name

    @property
    def collision_name(self) -> str:
        return Path(self.collision).name if self.collision is not None else self.visual_name


@dataclass
class VacuumTipSpec:
    name: str
    mesh: MeshSource
    inertial: Inertial = field(default_factory=Inertial)
    color: str = "white"
    calibration_file: str | None = None   # default CF_<name>.json


@dataclass
class VacuumToolSpec:
    name: str
    mesh: MeshSource
    tcp: Offsets
    tip: VacuumTipSpec
    inertial: Inertial = field(default_factory=Inertial)
    folder: str | None = None             # default: tool name
    color: str = "grey"


@dataclass
class JawSpec:
    gripper_kind: str                     # '1_jaw' / '2_jaws'
    tool: str
    name: str
    jaw_1: MeshSource
    jaw_2: MeshSource
    tcp: Offsets = field(default_factory=Offsets)
    joint_offset_mm: float = 0.0
    jaw_1_inertial: Inertial = field(default_factory=Inertial)
    jaw_2_inertial: Inertial = field(default_factory=Inertial)
    calibration_file: str | None = None


@dataclass
class ChuckSpec:
    kind: str                             # key of components.CHUCKS
    name: str
    mesh: MeshSource
    spawn: list[tuple[float, float, float]] = field(default_factory=list)  # metres, one per spawn prefix
    inertial: Inertial = field(default_factory=Inertial)
    color: str = "white"


@dataclass
class DispenserTipSpec:
    name: str
    mesh: MeshSource
    tcp_offset: float                     # metres along the dispenser axis
    dispensers: tuple[str, ...] = ("1K", "2K")
    inertial: Inertial = field(default_factory=Inertial)
    color: str = "orange"


@dataclass
class ConfocalSpec:
    name: str
    mesh: MeshSource
    x: float
    y: float
    z: float


def suggested_confocal_name(x: float, y: float, z: float) -> str:
    def mm(v):
        return fmt_num(round(v * 1000, 3)).rstrip("0").rstrip(".").replace(".", "_").replace("-", "m")
    return f"distance_sensor_z_{mm(z)}_y_{mm(y)}_x_{mm(x)}"


# ------------------------------------------------------------------ importer
class ComponentImporter:
    def __init__(self, repo: RepoPaths, catalog: Catalog | None = None):
        self.repo = repo
        self.catalog = catalog or Catalog(repo)

    # ------------------------------------------------------------ helpers
    def _new_changeset(self, title: str) -> ChangeSet:
        cs = ChangeSet(title)
        if self.repo.real_hw_bringup is None:
            cs.real_hw_bringup_missing = True
            cs.warnings.append("No real-hardware bringup file is configured: only the bringup file of the "
                               "repository is updated. The robot will not list the new component until its "
                               "bringup file is updated as well.")
        cs.notes.append(UNITY_NOTE)
        return cs

    def _check_name(self, name: str, what: str, existing: list[str] | set[str]) -> None:
        if not name or not NAME_RE.match(name):
            raise ImportValidationError(f"{what} name '{name}' is invalid: use letters, digits and '_' "
                                        "and start with a letter")
        if name == "empty":
            raise ImportValidationError(f"'{name}' is reserved")
        if name in existing:
            raise ImportValidationError(f"{what} '{name}' already exists")

    def _check_mesh(self, mesh: MeshSource, what: str, cs: ChangeSet) -> None:
        if mesh.collision is not None and mesh.collision_name == mesh.visual_name \
                and Path(mesh.collision).resolve() != Path(mesh.visual).resolve():
            raise ImportValidationError(f"{what}: visual and collision STL need different file names")
        if not mesh.visual_name.lower().endswith(".stl"):
            raise ImportValidationError(f"{what}: target file name must end with .STL")
        for label, path in (("visual", mesh.visual), ("collision", mesh.collision)):
            if path is None:
                continue
            info = inspect_stl(path)
            if not info.ok:
                raise ImportValidationError(f"{what} {label} STL: {info.summary()}")
            if info.likely_mm and mesh.scale == 1.0:
                cs.warnings.append(f"{what} {label} STL is {max(info.extents):.3g} units large - "
                                   "probably exported in mm instead of m")

    @staticmethod
    def _copy_mesh(cs: ChangeSet, mesh: MeshSource, target_dir: Path) -> None:
        cs.copies.append(FileCopy(Path(mesh.visual), target_dir / mesh.visual_name, mesh.scale))
        if mesh.collision is not None:
            cs.copies.append(FileCopy(Path(mesh.collision), target_dir / mesh.collision_name, mesh.scale))

    def _bringup_edits(self, cs: ChangeSet, summary: str, mutate: Callable[[dict], None]) -> None:
        for idx, path in enumerate(self.repo.bringup_files()):
            cs.edits.append(TextEdit(path, summary, lambda text, m=mutate: roundtrip_edit(text, m),
                                     required=idx == 0))

    def _calibration_file(self, cs: ChangeSet, file_name: str, component: str) -> None:
        path = self.repo.calibration_frames_dir / file_name
        if path.exists():
            cs.warnings.append(f"Calibration file {file_name} already exists and is reused")
        cs.new_files.append(NewFile(path, minimal_calibration_frames(component), skip_if_exists=True))

    @staticmethod
    def _tcp_config(tcp: Offsets) -> dict:
        return {
            "tool_TCP_x_offset": tcp.x, "tool_TCP_y_offset": tcp.y, "tool_TCP_z_offset": tcp.z,
            "tool_TCP_rx_offset": tcp.rx, "tool_TCP_ry_offset": tcp.ry, "tool_TCP_rz_offset": tcp.rz,
        }

    @staticmethod
    def _section(data: dict, *keys: str) -> dict:
        node = data
        for key in keys:
            if key not in node or node[key] is None:
                raise KeyError(f"bringup has no '{'/'.join(keys)}' section")
            node = node[key]
        return node

    @staticmethod
    def _append_unique(seq, value) -> None:
        if value not in seq:
            seq.append(value)

    # ------------------------------------------------------- vacuum tools
    def _tip_entry(self, tip: VacuumTipSpec, folder: str) -> tuple[dict, str]:
        cf = tip.calibration_file or f"CF_{tip.name}.json"
        entry = tip.inertial.to_config("inertia")
        entry.update({
            "color": tip.color,
            "visual_filename": f"{folder}/Tips/{tip.mesh.visual_name}",
            "collision_filename": f"{folder}/Tips/{tip.mesh.collision_name}",
            "calibration_file_name": cf,
        })
        return entry, cf

    def plan_vacuum_tool(self, spec: VacuumToolSpec) -> ChangeSet:
        cs = self._new_changeset(f"New vacuum tool '{spec.name}' with tip '{spec.tip.name}'")
        config_path = C.vacuum_config(self.repo)
        existing = load_yaml(config_path)
        self._check_name(spec.name, "Vacuum tool", existing)
        self._check_name(spec.tip.name, "Tip", [])
        folder = spec.folder or spec.name
        if not re.match(r"^[A-Za-z0-9_\-]+$", folder):
            raise ImportValidationError(f"Folder name '{folder}' is invalid")
        self._check_mesh(spec.mesh, "Tool", cs)
        self._check_mesh(spec.tip.mesh, "Tip", cs)

        mesh_root = C.vacuum_mesh_dir(self.repo) / folder
        self._copy_mesh(cs, spec.mesh, mesh_root)
        self._copy_mesh(cs, spec.tip.mesh, mesh_root / "Tips")

        entry = self._tcp_config(spec.tcp)
        entry.update(spec.inertial.to_config("plain"))
        entry.update({
            "color": spec.color,
            "visual_filename": f"{folder}/{spec.mesh.visual_name}",
            "collision_filename": f"{folder}/{spec.mesh.collision_name}",
        })
        tip_entry, cf = self._tip_entry(spec.tip, folder)
        entry[spec.tip.name] = tip_entry
        cs.edits.append(TextEdit(config_path, f"add tool '{spec.name}'",
                                 lambda text: insert_top_level(text, spec.name, entry)))

        def mutate(data):
            tools = self._section(data, C.TOOLS, C.VACUUM)
            seq = tools.get("availabe_tools")
            if seq is None:
                seq = tools["availabe_tools"] = CommentedSeq()
            if any(t.get("tool_name") == spec.name for t in seq):
                return
            item = CommentedMap()
            item["availabe_tips"] = CommentedSeq([spec.tip.name])
            item["tool_name"] = spec.name
            seq.append(item)

        self._bringup_edits(cs, f"list tool '{spec.name}'", mutate)
        self._calibration_file(cs, cf, spec.tip.name)
        return cs

    def plan_vacuum_tip(self, tool: str, tip: VacuumTipSpec) -> ChangeSet:
        cs = self._new_changeset(f"New tip '{tip.name}' for vacuum tool '{tool}'")
        config_path = C.vacuum_config(self.repo)
        existing = load_yaml(config_path)
        if tool not in existing:
            raise ImportValidationError(f"Vacuum tool '{tool}' is not in {config_path.name}")
        self._check_name(tip.name, "Tip", [k for k, v in existing[tool].items() if isinstance(v, dict)])
        self._check_mesh(tip.mesh, "Tip", cs)
        folder = self.catalog.vacuum_tool_folder(tool)
        self._copy_mesh(cs, tip.mesh, C.vacuum_mesh_dir(self.repo) / folder / "Tips")
        entry, cf = self._tip_entry(tip, folder)
        cs.edits.append(TextEdit(config_path, f"add tip '{tip.name}' to '{tool}'",
                                 lambda text: insert_nested(text, tool, tip.name, entry)))

        def mutate(data):
            tools = self._section(data, C.TOOLS, C.VACUUM)
            seq = tools.get("availabe_tools")
            if seq is None:
                seq = tools["availabe_tools"] = CommentedSeq()
            for item in seq:
                if item.get("tool_name") == tool:
                    tips = item.get("availabe_tips")
                    if tips is None:
                        tips = item["availabe_tips"] = CommentedSeq()
                    self._append_unique(tips, tip.name)
                    return
            item = CommentedMap()
            item["availabe_tips"] = CommentedSeq([tip.name])
            item["tool_name"] = tool
            seq.append(item)

        self._bringup_edits(cs, f"list tip '{tip.name}' for '{tool}'", mutate)
        self._calibration_file(cs, cf, tip.name)
        return cs

    # ---------------------------------------------------------------- jaws
    def plan_jaw(self, spec: JawSpec) -> ChangeSet:
        kind = C.GRIPPERS[spec.gripper_kind]
        cs = self._new_changeset(f"New jaws '{spec.name}' for {kind.label} '{spec.tool}'")
        config_path = kind.config(self.repo)
        existing = load_yaml(config_path)
        if spec.tool not in existing:
            raise ImportValidationError(f"Gripper '{spec.tool}' is not in {config_path.name}")
        self._check_name(spec.name, "Jaw", [k for k, v in existing[spec.tool].items() if isinstance(v, dict)])
        self._check_mesh(spec.jaw_1, "Jaw 1", cs)
        self._check_mesh(spec.jaw_2, "Jaw 2", cs)
        if spec.jaw_1.visual_name == spec.jaw_2.visual_name:
            raise ImportValidationError("Jaw 1 and jaw 2 need different STL file names")
        mesh_dir = self.catalog.jaw_mesh_dir(spec.gripper_kind, spec.tool)
        self._copy_mesh(cs, spec.jaw_1, mesh_dir)
        self._copy_mesh(cs, spec.jaw_2, mesh_dir)

        cf = spec.calibration_file or f"CF_{spec.name}.json"
        entry: dict = {"calibration_file_name": cf}
        entry.update(self._tcp_config(spec.tcp))
        entry["joint_offset_value"] = spec.joint_offset_mm
        for label, mesh, inertial in (("Jaw_1", spec.jaw_1, spec.jaw_1_inertial),
                                      ("Jaw_2", spec.jaw_2, spec.jaw_2_inertial)):
            sub = inertial.to_config("inertia")
            sub.update({"visual_filename": mesh.visual_name, "collision_filename": mesh.collision_name})
            entry[label] = sub
        cs.edits.append(TextEdit(config_path, f"add jaws '{spec.name}' to '{spec.tool}'",
                                 lambda text: insert_nested(text, spec.tool, spec.name, entry)))

        def mutate(data):
            section = self._section(data, C.TOOLS, kind.bringup_key)
            seq = section.get("available_tools")
            if seq is None:
                seq = section["available_tools"] = CommentedSeq()
            for item in seq:
                if item.get("tool_name") == spec.tool:
                    jaws = item.get("available_jaws")
                    if jaws is None:
                        jaws = item["available_jaws"] = CommentedSeq()
                    self._append_unique(jaws, spec.name)
                    return
            item = CommentedMap()
            item["available_jaws"] = CommentedSeq([spec.name])
            item["tool_name"] = spec.tool
            seq.append(item)

        self._bringup_edits(cs, f"list jaws '{spec.name}' for '{spec.tool}'", mutate)
        self._calibration_file(cs, cf, spec.name)
        return cs

    # -------------------------------------------------------------- chucks
    def plan_chuck(self, spec: ChuckSpec) -> ChangeSet:
        kind = C.CHUCKS[spec.kind]
        if kind.needs_smarpod and not self.repo.has_smarpod:
            raise ImportValidationError("The smarpod model was not found - smarpod chucks cannot be added")
        cs = self._new_changeset(f"New {kind.label.lower()} '{spec.name}'")
        config_path = kind.config(self.repo)
        self._check_name(spec.name, "Chuck", load_yaml(config_path))
        self._check_mesh(spec.mesh, "Chuck", cs)
        spawn = list(spec.spawn) + [(0.0, 0.0, 0.0)] * (len(kind.spawn_prefixes) - len(spec.spawn))
        self._copy_mesh(cs, spec.mesh, kind.mesh_dir(self.repo))

        entry: dict = {}
        for prefix, (sx, sy, sz) in zip(kind.spawn_prefixes, spawn):
            entry.update({f"{prefix}_x": sx, f"{prefix}_y": sy, f"{prefix}_z": sz})
        entry.update(spec.inertial.to_config("plain"))
        entry.update({"color": spec.color, "visual_filename": spec.mesh.visual_name,
                      "collision_filename": spec.mesh.collision_name})
        cs.edits.append(TextEdit(config_path, f"add chuck '{spec.name}'",
                                 lambda text: insert_top_level(text, spec.name, entry)))

        def mutate(data):
            section = self._section(data, kind.bringup_section)
            seq = section.get(kind.bringup_list)
            if seq is None:
                seq = section[kind.bringup_list] = CommentedSeq()
            self._append_unique(seq, spec.name)

        self._bringup_edits(cs, f"list chuck '{spec.name}'", mutate)
        return cs

    # ----------------------------------------------------- dispenser tips
    def plan_dispenser_tip(self, spec: DispenserTipSpec) -> ChangeSet:
        if not spec.dispensers:
            raise ImportValidationError("Select at least one dispenser (1K / 2K)")
        cs = self._new_changeset(f"New dispenser tip '{spec.name}' ({' + '.join(spec.dispensers)})")
        self._check_mesh(spec.mesh, "Dispenser tip", cs)
        self._copy_mesh(cs, spec.mesh, C.dispenser_mesh_dir(self.repo))
        for key in spec.dispensers:
            kind = C.DISPENSERS[key]
            config_path = self.repo.config(kind.config_name)
            self._check_name(spec.name, f"{key} dispenser tip", load_yaml(config_path))
            entry = {kind.offset_key: spec.tcp_offset}
            entry.update(spec.inertial.to_config("plain"))
            entry.update({"color": spec.color, "visual_filename": spec.mesh.visual_name,
                          "collision_filename": spec.mesh.collision_name})
            cs.edits.append(TextEdit(config_path, f"add tip '{spec.name}'",
                                     lambda text, e=entry: insert_top_level(text, spec.name, e)))

            def mutate(data, section_key=kind.bringup_section):
                section = self._section(data, section_key)
                seq = section.get(C.DISPENSER_LIST_KEY)
                if seq is None:
                    seq = section[C.DISPENSER_LIST_KEY] = CommentedSeq()
                self._append_unique(seq, spec.name)

            self._bringup_edits(cs, f"list {key} tip '{spec.name}'", mutate)
        return cs

    # ------------------------------------------------------------ confocal
    def plan_confocal(self, spec: ConfocalSpec) -> ChangeSet:
        cs = self._new_changeset(f"New confocal sensor head config '{spec.name}'")
        config_path = C.confocal_config(self.repo)
        self._check_name(spec.name, "Confocal config", load_yaml(config_path))
        self._check_mesh(spec.mesh, "Confocal head", cs)
        self._copy_mesh(cs, spec.mesh, C.confocal_mesh_dir(self.repo))
        entry = {"x": spec.x, "y": spec.y, "z": spec.z,
                 "visual_filename": spec.mesh.visual_name, "collision_filename": spec.mesh.collision_name}
        cs.edits.append(TextEdit(config_path, f"add config '{spec.name}'",
                                 lambda text: insert_top_level(text, spec.name, entry)))

        def mutate(data):
            section = self._section(data, C.CONFOCAL_SECTION)
            seq = section.get(C.CONFOCAL_LIST_KEY)
            if seq is None:
                seq = section[C.CONFOCAL_LIST_KEY] = CommentedSeq()
            self._append_unique(seq, spec.name)

        self._bringup_edits(cs, f"list config '{spec.name}'", mutate)
        return cs
