"""A planned import: file copies, text edits and new files.

A ChangeSet is computed completely in memory first (``prepare``), so every error
surfaces before anything is written. The same in-memory result is used by the
viewer to preview a component before it exists in the repository.
"""

from __future__ import annotations

import filecmp
import shutil
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np


class ChangeSetError(RuntimeError):
    pass


@dataclass
class FileCopy:
    src: Path
    dst: Path
    scale: float = 1.0  # 0.001 converts an STL exported in mm into metres

    def describe(self) -> str:
        note = " (converted mm -> m)" if self.scale != 1.0 else ""
        return f"copy  {self.src}  ->  {self.dst}{note}"


@dataclass
class FileMove:
    src: Path
    dst: Path

    def describe(self) -> str:
        return f"move  {self.src}  ->  {self.dst}"


@dataclass
class TextEdit:
    path: Path
    summary: str
    transform: Callable[[str], str]
    required: bool = True  # a failing optional edit becomes a warning

    def describe(self) -> str:
        return f"edit  {self.path}: {self.summary}"


@dataclass
class NewFile:
    path: Path
    content: str
    skip_if_exists: bool = False

    def describe(self) -> str:
        return f"new   {self.path}"


@dataclass
class ChangeSet:
    title: str
    copies: list[FileCopy] = field(default_factory=list)
    edits: list[TextEdit] = field(default_factory=list)
    new_files: list[NewFile] = field(default_factory=list)
    moves: list[FileMove] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    real_hw_bringup_missing: bool = False

    # ------------------------------------------------------------------ views
    def describe(self) -> list[str]:
        return ([c.describe() for c in self.copies] + [m.describe() for m in self.moves]
                + [e.describe() for e in self.edits] + [n.describe() for n in self.new_files])

    def virtual_files(self) -> dict[Path, FileCopy]:
        """Destination path -> copy, used to render meshes that are not copied yet."""
        return {_norm(c.dst): c for c in self.copies}

    # ---------------------------------------------------------------- prepare
    def prepare(self) -> tuple[dict[Path, str], list[str]]:
        """Compute all edited texts in memory. Returns (texts, warnings)."""
        texts: dict[Path, str] = {}
        warnings = list(self.warnings)
        for edit in self.edits:
            key = _norm(edit.path)
            try:
                current = texts[key] if key in texts else edit.path.read_text(encoding="utf-8")
                texts[key] = edit.transform(current)
            except Exception as exc:  # noqa: BLE001 - reported to the user
                if edit.required:
                    raise ChangeSetError(f"{edit.path.name}: {exc}") from exc
                warnings.append(f"Skipped optional edit of {edit.path}: {exc}")
        for copy in self.copies:
            if not copy.src.is_file():
                raise ChangeSetError(f"Source file '{copy.src}' does not exist")
            if copy.dst.exists() and (copy.scale != 1.0 or not filecmp.cmp(copy.src, copy.dst, shallow=False)):
                raise ChangeSetError(f"'{copy.dst}' already exists with different content. "
                                     "Rename the STL file or remove the existing one.")
        for new in self.new_files:
            if new.path.exists() and not new.skip_if_exists:
                raise ChangeSetError(f"'{new.path}' already exists")
        for move in self.moves:
            if not move.src.is_file():
                raise ChangeSetError(f"'{move.src}' does not exist")
            if move.dst.exists():
                raise ChangeSetError(f"'{move.dst}' already exists")
        return texts, warnings

    def preview_texts(self) -> dict[Path, str]:
        """Edited file texts for the live preview; failing edits are simply left out."""
        texts: dict[Path, str] = {}
        for edit in self.edits:
            key = _norm(edit.path)
            try:
                current = texts[key] if key in texts else edit.path.read_text(encoding="utf-8")
                texts[key] = edit.transform(current)
            except Exception:  # noqa: BLE001 - preview is best effort
                continue
        return texts

    # ------------------------------------------------------------------ apply
    def apply(self) -> list[str]:
        """Write everything. On failure the files touched so far are restored."""
        texts, warnings = self.prepare()
        backups: dict[Path, bytes | None] = {}

        def remember(path: Path) -> None:
            key = _norm(path)
            if key not in backups:
                backups[key] = path.read_bytes() if path.exists() else None

        try:
            for move in self.moves:
                remember(move.src)
                remember(move.dst)
                move.src.rename(move.dst)
            for copy in self.copies:
                remember(copy.dst)
                copy.dst.parent.mkdir(parents=True, exist_ok=True)
                if copy.scale == 1.0:
                    shutil.copyfile(copy.src, copy.dst)
                else:
                    import trimesh
                    mesh = trimesh.load(copy.src, force="mesh")
                    mesh.apply_transform(np.diag([copy.scale] * 3 + [1.0]))
                    mesh.export(copy.dst, file_type="stl")
            for path, text in texts.items():
                remember(path)
                newline = "\r\n" if b"\r\n" in (backups[_norm(path)] or b"") else "\n"
                with open(path, "w", encoding="utf-8", newline=newline) as fh:
                    fh.write(text)
            for new in self.new_files:
                if new.path.exists() and new.skip_if_exists:
                    warnings.append(f"Kept existing file {new.path}")
                    continue
                remember(new.path)
                new.path.parent.mkdir(parents=True, exist_ok=True)
                with open(new.path, "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(new.content)
        except Exception as exc:
            for path, content in backups.items():
                try:
                    if content is None:
                        path.unlink(missing_ok=True)
                    else:
                        path.write_bytes(content)
                except OSError:
                    pass
            raise ChangeSetError(f"The change failed and was rolled back: {exc}") from exc
        return warnings


def _norm(path: Path) -> Path:
    return Path(path).resolve()
