"""Renaming of existing configurations.

A rename changes
* the key of the entry in its config file (text edit, rest of the file untouched),
* the entries in the 'available' lists and the matching ``use_*`` selection in the repository
  bringup file and, if configured, the real-hardware bringup file,
* for tips and jaws optionally the calibration frame file ``CF_<old>.json`` -> ``CF_<new>.json``
  (only if no other entry uses the same file).

Other mentions of the old name (code, docs, generated Unity files) are reported, not changed.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

from . import components as C
from .catalog import load_yaml
from .changeset import ChangeSet, FileMove, TextEdit
from .importer import ComponentImporter, ImportValidationError
from .references import find_references
from .yaml_io import rename_key, set_scalar

CATEGORIES = {
    "vacuum_tool": "vacuum tool",
    "vacuum_tip": "vacuum tip",
    "gripper": "parallel gripper",
    "jaw": "jaw set",
    "chuck": "chuck",
    "dispenser_tip": "dispense needle",
    "confocal": "confocal sensor head config",
}
MAX_LISTED_FILES = 15


@dataclass(frozen=True)
class RenameTarget:
    category: str               # key of CATEGORIES
    name: str
    parent: str | None = None   # vacuum tool of a tip, gripper of a jaw set
    kind: str | None = None     # gripper kind ('1_jaw'/'2_jaws'), chuck kind, dispenser kind ('1K'/'2K')

    @property
    def label(self) -> str:
        text = CATEGORIES[self.category]
        if self.category == "chuck" and self.kind:
            text = C.CHUCKS[self.kind].label.lower()
        if self.category == "dispenser_tip" and self.kind:
            text = f"{self.kind} {text}"
        return text

    @property
    def has_calibration_file(self) -> bool:
        return self.category in ("vacuum_tip", "jaw")


def _rename_in_list(seq: Any, old: str, new: str) -> None:
    if seq is None:
        return
    for idx, value in enumerate(seq):
        if value == old:
            seq[idx] = new


def _all_calibration_files(data: Any) -> list[str]:
    found = []
    if isinstance(data, dict):
        for key, value in data.items():
            if key == "calibration_file_name":
                found.append(str(value))
            else:
                found.extend(_all_calibration_files(value))
    return found


class ComponentRenamer(ComponentImporter):

    # ------------------------------------------------------------ locations
    def _config_location(self, t: RenameTarget) -> tuple[Path, list[str]]:
        if t.category == "vacuum_tool":
            return C.vacuum_config(self.repo), [t.name]
        if t.category == "vacuum_tip":
            return C.vacuum_config(self.repo), [t.parent, t.name]
        if t.category == "gripper":
            return C.GRIPPERS[t.kind].config(self.repo), [t.name]
        if t.category == "jaw":
            return C.GRIPPERS[t.kind].config(self.repo), [t.parent, t.name]
        if t.category == "chuck":
            spec = C.CHUCKS[t.kind]
            if spec.needs_smarpod and not self.repo.has_smarpod:
                raise ImportValidationError("The smarpod model was not found")
            return spec.config(self.repo), [t.name]
        if t.category == "dispenser_tip":
            return self.repo.config(C.DISPENSERS[t.kind].config_name), [t.name]
        if t.category == "confocal":
            return C.confocal_config(self.repo), [t.name]
        raise ImportValidationError(f"Unknown category '{t.category}'")

    def _bringup_names(self, t: RenameTarget) -> list[str]:
        """Names already used in the same bringup list (to avoid collisions)."""
        data = self.catalog.bringup
        try:
            if t.category in ("vacuum_tool", "vacuum_tip"):
                tools = data[C.TOOLS][C.VACUUM].get("availabe_tools") or []
                if t.category == "vacuum_tool":
                    return [x.get("tool_name") for x in tools]
                return next((list(x.get("availabe_tips") or []) for x in tools if x.get("tool_name") == t.parent), [])
            if t.category in ("gripper", "jaw"):
                tools = data[C.TOOLS][C.GRIPPERS[t.kind].bringup_key].get("available_tools") or []
                if t.category == "gripper":
                    return [x.get("tool_name") for x in tools]
                return next((list(x.get("available_jaws") or []) for x in tools if x.get("tool_name") == t.parent), [])
            if t.category == "chuck":
                spec = C.CHUCKS[t.kind]
                return list(data[spec.bringup_section].get(spec.bringup_list) or [])
            if t.category == "dispenser_tip":
                return list(data[C.DISPENSERS[t.kind].bringup_section].get(C.DISPENSER_LIST_KEY) or [])
            if t.category == "confocal":
                return list(data[C.CONFOCAL_SECTION].get(C.CONFOCAL_LIST_KEY) or [])
        except (KeyError, AttributeError, TypeError):
            return []
        return []

    # ---------------------------------------------------------- bringup
    def _bringup_mutation(self, t: RenameTarget, new: str):
        old = t.name

        def mutate(data):
            if t.category in ("vacuum_tool", "vacuum_tip", "gripper", "jaw"):
                key = C.VACUUM if t.category.startswith("vacuum") else C.GRIPPERS[t.kind].bringup_key
                list_key = "availabe_tools" if key == C.VACUUM else "available_tools"
                sub_key = "availabe_tips" if key == C.VACUUM else "available_jaws"
                use_sub = "use_tip" if key == C.VACUUM else "use_jaw_type"
                section = self._section(data, C.TOOLS, key)
                tools = section.get(list_key) or []
                if t.category in ("vacuum_tool", "gripper"):
                    for item in tools:
                        if item.get("tool_name") == old:
                            item["tool_name"] = new
                    if section.get("use_tool") == old:
                        section["use_tool"] = new
                else:
                    for item in tools:
                        if item.get("tool_name") == t.parent:
                            _rename_in_list(item.get(sub_key), old, new)
                    if section.get("use_tool") == t.parent and section.get(use_sub) == old:
                        section[use_sub] = new
            elif t.category == "chuck":
                spec = C.CHUCKS[t.kind]
                section = self._section(data, spec.bringup_section)
                _rename_in_list(section.get(spec.bringup_list), old, new)
                if section.get(spec.use_key) == old:
                    section[spec.use_key] = new
            elif t.category == "dispenser_tip":
                section = self._section(data, C.DISPENSERS[t.kind].bringup_section)
                _rename_in_list(section.get(C.DISPENSER_LIST_KEY), old, new)
                if section.get("use_dispenser_tip") == old:
                    section["use_dispenser_tip"] = new
            elif t.category == "confocal":
                section = self._section(data, C.CONFOCAL_SECTION)
                _rename_in_list(section.get(C.CONFOCAL_LIST_KEY), old, new)
                if section.get("use_config") == old:
                    section["use_config"] = new

        return mutate

    # -------------------------------------------------------------- plan
    def plan_rename(self, target: RenameTarget, new_name: str, rename_calibration: bool = True,
                    scan_references: bool = True) -> ChangeSet:
        old = target.name
        if new_name == old:
            raise ImportValidationError("The new name is the same as the old one")
        if old == "empty":
            raise ImportValidationError("'empty' cannot be renamed")
        config_path, key_path = self._config_location(target)
        config = load_yaml(config_path)
        scope = config
        for part in key_path[:-1]:
            scope = scope.get(part) or {}
        if old not in scope:
            raise ImportValidationError(f"'{'/'.join(key_path)}' is not in {config_path.name}")
        self._check_name(new_name, target.label.capitalize(),
                         [k for k, v in scope.items() if isinstance(v, dict) or len(key_path) == 1])
        if new_name in self._bringup_names(target):
            raise ImportValidationError(f"'{new_name}' is already listed in the bringup file")

        cs = self._new_changeset(f"Rename {target.label} '{old}' to '{new_name}'")
        cs.edits.append(TextEdit(config_path, f"rename '{'/'.join(key_path)}' to '{new_name}'",
                                 lambda text: rename_key(text, key_path, new_name)))

        if target.has_calibration_file:
            self._plan_calibration_rename(cs, target, new_name, config, config_path, key_path, rename_calibration)

        self._bringup_edits(cs, f"rename '{old}' to '{new_name}' (lists and selection)",
                            self._bringup_mutation(target, new_name))
        if scan_references:
            self._report_references(cs, old)
        return cs

    def _plan_calibration_rename(self, cs, target, new_name, config, config_path, key_path, enabled) -> None:
        entry = config
        for part in key_path:
            entry = entry[part]
        current = entry.get("calibration_file_name")
        expected = f"CF_{target.name}.json"
        if not enabled or not current:
            return
        if current != expected:
            cs.notes.append(f"Calibration file '{current}' does not follow CF_<name>.json and is kept.")
            return
        users = _all_calibration_files(config).count(current)
        if users > 1:
            cs.warnings.append(f"Calibration file '{current}' is used by {users} entries and is not renamed.")
            return
        new_cf = f"CF_{new_name}.json"
        src = self.repo.calibration_frames_dir / current
        dst = self.repo.calibration_frames_dir / new_cf
        if dst.exists():
            cs.warnings.append(f"'{new_cf}' already exists - the calibration file is not renamed.")
            return
        if src.is_file():
            cs.moves.append(FileMove(src, dst))
        else:
            cs.warnings.append(f"'{current}' does not exist; only the reference is changed to '{new_cf}'.")
        renamed_path = key_path[:-1] + [new_name, "calibration_file_name"]
        cs.edits.append(TextEdit(config_path, f"calibration_file_name -> '{new_cf}'",
                                 lambda text: set_scalar(text, renamed_path, new_cf)))

    def _report_references(self, cs: ChangeSet, old: str) -> None:
        roots = [self.repo.pm_robot]
        if self.repo.smarpod is not None:
            roots.append(self.repo.smarpod)
        hits = find_references(roots, old, cs.preview_texts())
        if not hits:
            return
        lines = []
        for path, count in sorted(hits.items(), key=lambda kv: str(kv[0]))[:MAX_LISTED_FILES]:
            try:
                shown = path.relative_to(self.repo.pm_robot.parent)
            except ValueError:
                shown = path
            lines.append(f"{shown} ({count}x)")
        more = len(hits) - MAX_LISTED_FILES
        if more > 0:
            lines.append(f"... and {more} more file(s)")
        cs.warnings.append(f"'{old}' is still mentioned in these files. They are not changed: STL file names are "
                           "kept, other entries may share the name, and code or docs need a manual check. Generated "
                           "Unity files are updated by regenerating them:\n  "
                           + "\n  ".join(lines))
