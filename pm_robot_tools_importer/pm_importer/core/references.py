"""Finds where a component name is still mentioned (code, docs, generated Unity files...)."""

from __future__ import annotations

import os
import re
from pathlib import Path

TEXT_SUFFIXES = {".py", ".yaml", ".yml", ".json", ".xacro", ".urdf", ".xml", ".launch", ".cpp", ".hpp", ".h",
                 ".c", ".md", ".txt", ".cfg", ".ini", ".toml", ".sdf", ".srdf", ".rviz"}
SKIP_DIRS = {".git", "build", "install", "log", "__pycache__", "node_modules", "meshes", ".venv", "venv",
             "pm_robot_tools_importer"}  # this application (its tests mention real component names)
MAX_SIZE = 5 * 1024 * 1024


def name_pattern(name: str) -> re.Pattern:
    return re.compile(rf"(?<![A-Za-z0-9_]){re.escape(name)}(?![A-Za-z0-9_])")


def find_references(roots: list[Path], name: str, overrides: dict[Path, str] | None = None) -> dict[Path, int]:
    """Occurrences of ``name`` as a whole word per file. ``overrides`` replaces file contents
    (the state after a planned change)."""
    pattern = name_pattern(name)
    overrides = {Path(p).resolve(): t for p, t in (overrides or {}).items()}
    hits: dict[Path, int] = {}
    seen: set[Path] = set()
    for root in roots:
        for dirpath, dirnames, filenames in os.walk(root):
            dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
            for filename in filenames:
                path = Path(dirpath, filename).resolve()
                if path in seen or path.suffix.lower() not in TEXT_SUFFIXES:
                    continue
                seen.add(path)
                if path in overrides:
                    text = overrides[path]
                else:
                    try:
                        if path.stat().st_size > MAX_SIZE:
                            continue
                        text = path.read_text(encoding="utf-8", errors="ignore")
                    except OSError:
                        continue
                count = len(pattern.findall(text))
                if count:
                    hits[path] = count
    return hits
