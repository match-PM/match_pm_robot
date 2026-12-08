"""Reads which components are available (config entries + bringup lists) and checks consistency."""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from . import components as C
from .repo import RepoPaths

GRIPPER_META_KEYS = {"xacro_file"}
JAW_SUBKEYS = ("Jaw_1", "Jaw_2")


@dataclass
class Item:
    name: str
    in_config: bool = True
    in_bringup: bool = True
    config: dict[str, Any] | None = None
    children: list["Item"] = field(default_factory=list)
    issues: list[str] = field(default_factory=list)

    @property
    def status(self) -> str:
        if not self.in_config:
            return "missing in config"
        if not self.in_bringup:
            return "not in bringup"
        if self.issues:
            return "; ".join(self.issues)
        return ""

    def child(self, name: str) -> "Item | None":
        return next((c for c in self.children if c.name == name), None)


def load_yaml(path: Path) -> Any:
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh) or {}


class Catalog:
    def __init__(self, repo: RepoPaths):
        self.repo = repo
        self.reload()

    def reload(self) -> None:
        self.bringup = load_yaml(self.repo.bringup_config)

    # ------------------------------------------------------------- helpers
    @staticmethod
    def _mesh_issues(entry: dict, mesh_dir: Path, keys=("visual_filename", "collision_filename")) -> list[str]:
        issues = []
        for key in keys:
            name = entry.get(key) if isinstance(entry, dict) else None
            if name and not (mesh_dir / name).is_file():
                issues.append(f"{key} '{name}' not found")
        return issues

    @staticmethod
    def _merge(config_names: list[str], bringup_names: list[str]) -> list[tuple[str, bool, bool]]:
        names = list(bringup_names) + [n for n in config_names if n not in bringup_names]
        return [(n, n in config_names, n in bringup_names) for n in names]

    # ------------------------------------------------------------- vacuum
    def vacuum_tools(self) -> list[Item]:
        cfg = load_yaml(C.vacuum_config(self.repo))
        mesh_dir = C.vacuum_mesh_dir(self.repo)
        section = self.bringup.get(C.TOOLS, {}).get(C.VACUUM, {})
        bringup_tools = {t["tool_name"]: list(t.get("availabe_tips") or []) for t in section.get("availabe_tools") or []}
        items = []
        for name, in_cfg, in_bu in self._merge(list(cfg), list(bringup_tools)):
            entry = cfg.get(name) or {}
            item = Item(name, in_cfg, in_bu, entry, issues=self._mesh_issues(entry, mesh_dir))
            cfg_tips = [k for k, v in entry.items() if isinstance(v, dict)]
            for tip, tip_cfg, tip_bu in self._merge(cfg_tips, bringup_tools.get(name, [])):
                tip_entry = entry.get(tip) or {}
                tip_item = Item(tip, tip_cfg, tip_bu or not in_bu, tip_entry,
                                issues=self._mesh_issues(tip_entry, mesh_dir))
                cf = tip_entry.get("calibration_file_name")
                if cf and not (self.repo.calibration_frames_dir / cf).is_file():
                    tip_item.issues.append(f"calibration file '{cf}' not found")
                item.children.append(tip_item)
            items.append(item)
        return items

    def vacuum_tool_folder(self, tool: str) -> str:
        """Folder (relative to Schunk_Vacuum_Tools) that holds the meshes of ``tool``."""
        entry = load_yaml(C.vacuum_config(self.repo)).get(tool) or {}
        visual = str(entry.get("visual_filename", ""))
        return visual.rsplit("/", 1)[0] if "/" in visual else tool

    # ------------------------------------------------------------ grippers
    def grippers(self, kind: str) -> list[Item]:
        spec = C.GRIPPERS[kind]
        cfg = load_yaml(spec.config(self.repo))
        section = self.bringup.get(C.TOOLS, {}).get(spec.bringup_key, {})
        bringup_tools = {t["tool_name"]: list(t.get("available_jaws") or [])
                         for t in section.get("available_tools") or []}
        items = []
        for name, in_cfg, in_bu in self._merge(list(cfg), list(bringup_tools)):
            entry = cfg.get(name) or {}
            item = Item(name, in_cfg, in_bu, entry)
            mesh_dir = None
            try:
                mesh_dir = self.jaw_mesh_dir(kind, name) if in_cfg else None
            except (OSError, ValueError) as exc:
                item.issues.append(str(exc))
            cfg_jaws = [k for k, v in entry.items() if isinstance(v, dict) and k not in GRIPPER_META_KEYS]
            for jaw, jaw_cfg, jaw_bu in self._merge(cfg_jaws, bringup_tools.get(name, [])):
                jaw_entry = entry.get(jaw) or {}
                jaw_item = Item(jaw, jaw_cfg, jaw_bu or not in_bu, jaw_entry)
                if mesh_dir is not None:
                    for sub in JAW_SUBKEYS:
                        jaw_item.issues += [f"{sub}: {m}" for m in self._mesh_issues(jaw_entry.get(sub) or {}, mesh_dir)]
                item.children.append(jaw_item)
            items.append(item)
        return items

    def gripper_xacro(self, kind: str, tool: str) -> Path:
        spec = C.GRIPPERS[kind]
        entry = load_yaml(spec.config(self.repo)).get(tool) or {}
        if "xacro_file" not in entry:
            raise ValueError(f"Gripper '{tool}' has no xacro_file")
        return self.repo.description / "urdf" / "pm_Schunk_Tools" / spec.xacro_dir / entry["xacro_file"]

    def jaw_mesh_dir(self, kind: str, tool: str) -> Path:
        """Folder the gripper xacro loads its jaw meshes from."""
        xacro = self.gripper_xacro(kind, tool)
        text = xacro.read_text(encoding="utf-8")
        match = re.search(r"\$\(find pm_robot_description\)/(meshes/[^\"$]*?)/?\$\{Gripper_jaw_1_visual_filename\}", text)
        if not match:
            raise ValueError(f"Could not find the jaw mesh folder in {xacro.name}")
        return self.repo.description / match.group(1)

    # -------------------------------------------------------------- chucks
    def chucks(self, kind: str) -> list[Item]:
        spec = C.CHUCKS[kind]
        if spec.needs_smarpod and not self.repo.has_smarpod:
            return []
        cfg = load_yaml(spec.config(self.repo))
        mesh_dir = spec.mesh_dir(self.repo)
        bringup_names = list(self.bringup.get(spec.bringup_section, {}).get(spec.bringup_list) or [])
        return [Item(n, c, b, cfg.get(n), issues=self._mesh_issues(cfg.get(n) or {}, mesh_dir))
                for n, c, b in self._merge(list(cfg), bringup_names)]

    # ----------------------------------------------------------- dispenser
    def dispenser_tips(self, kind: str) -> list[Item]:
        spec = C.DISPENSERS[kind]
        cfg = load_yaml(self.repo.config(spec.config_name))
        mesh_dir = C.dispenser_mesh_dir(self.repo)
        bringup_names = list(self.bringup.get(spec.bringup_section, {}).get(C.DISPENSER_LIST_KEY) or [])
        return [Item(n, c, b, cfg.get(n), issues=self._mesh_issues(cfg.get(n) or {}, mesh_dir))
                for n, c, b in self._merge(list(cfg), bringup_names)]

    # ------------------------------------------------------------ confocal
    def confocal_heads(self) -> list[Item]:
        cfg = load_yaml(C.confocal_config(self.repo))
        mesh_dir = C.confocal_mesh_dir(self.repo)
        bringup_names = list(self.bringup.get(C.CONFOCAL_SECTION, {}).get(C.CONFOCAL_LIST_KEY) or [])
        return [Item(n, c, b, cfg.get(n), issues=self._mesh_issues(cfg.get(n) or {}, mesh_dir))
                for n, c, b in self._merge(list(cfg), bringup_names)]

    # ------------------------------------------------------------- report
    def issues(self) -> list[str]:
        report: list[str] = []

        def collect(prefix: str, items: list[Item]) -> None:
            for item in items:
                if item.status:
                    report.append(f"{prefix}{item.name}: {item.status}")
                collect(f"{prefix}{item.name} / ", item.children)

        collect("Vacuum tool ", self.vacuum_tools())
        for kind, spec in C.GRIPPERS.items():
            collect(f"{spec.label}: ", self.grippers(kind))
        for kind, spec in C.CHUCKS.items():
            collect(f"{spec.label}: ", [i for i in self.chucks(kind) if i.name != "empty"])
        for kind in C.DISPENSERS:
            collect(f"{kind} dispenser tip: ", [i for i in self.dispenser_tips(kind) if i.name != "empty"])
        collect("Confocal head: ", self.confocal_heads())
        return report

    def all_names(self) -> set[str]:
        """Every component name in use (to warn about duplicates across categories)."""
        names: set[str] = set()
        for item in self.vacuum_tools():
            names.add(item.name)
            names.update(c.name for c in item.children)
        for kind in C.GRIPPERS:
            for item in self.grippers(kind):
                names.add(item.name)
                names.update(c.name for c in item.children)
        for kind in C.CHUCKS:
            names.update(i.name for i in self.chucks(kind))
        for kind in C.DISPENSERS:
            names.update(i.name for i in self.dispenser_tips(kind))
        names.update(i.name for i in self.confocal_heads())
        return names
