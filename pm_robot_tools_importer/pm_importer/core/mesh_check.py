"""Sanity checks for STL files before they are imported."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

LIKELY_MM_EXTENT = 0.5  # metres; robot tools/chucks are far smaller than this


@dataclass
class MeshInfo:
    path: Path
    ok: bool
    extents: tuple[float, float, float] = (0.0, 0.0, 0.0)
    bounds_min: tuple[float, float, float] = (0.0, 0.0, 0.0)
    bounds_max: tuple[float, float, float] = (0.0, 0.0, 0.0)
    triangles: int = 0
    watertight: bool = False
    likely_mm: bool = False
    messages: list[str] = field(default_factory=list)

    def summary(self) -> str:
        if not self.ok:
            return "; ".join(self.messages)
        ex = " x ".join(f"{v * 1000:.1f}" for v in self.extents)
        text = f"{self.triangles} triangles, size {ex} mm"
        if self.messages:
            text += " - " + "; ".join(self.messages)
        return text


def inspect_stl(path: str | Path) -> MeshInfo:
    path = Path(path)
    info = MeshInfo(path, ok=False)
    if not path.is_file():
        info.messages.append("File not found")
        return info
    if path.suffix.lower() != ".stl":
        info.messages.append("Only STL files are supported")
        return info
    try:
        import trimesh
        mesh = trimesh.load(path, force="mesh")
    except Exception as exc:  # noqa: BLE001
        info.messages.append(f"Cannot read STL: {exc}")
        return info
    if mesh.is_empty or len(mesh.faces) == 0:
        info.messages.append("STL contains no triangles")
        return info
    info.ok = True
    info.triangles = int(len(mesh.faces))
    info.bounds_min = tuple(float(v) for v in mesh.bounds[0])
    info.bounds_max = tuple(float(v) for v in mesh.bounds[1])
    info.extents = tuple(float(v) for v in mesh.extents)
    info.watertight = bool(mesh.is_watertight)
    if max(info.extents) > LIKELY_MM_EXTENT:
        info.likely_mm = True
        info.messages.append("larger than 0.5 m - probably exported in mm")
    if not info.watertight:
        info.messages.append("not watertight")
    return info
