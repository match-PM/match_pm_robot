"""Draws a core.scene.Scene into any pyvista plotter (Qt widget or off-screen)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pyvista as pv

from ..core.scene import Scene

HIGHLIGHT_RGB = (0.95, 0.55, 0.10)   # selected component
SECONDARY_RGB = (0.15, 0.55, 0.85)   # second part (tip, jaw 2, other chuck)
AXIS_RGB = ((0.85, 0.1, 0.1), (0.1, 0.7, 0.1), (0.1, 0.25, 0.9))


class MeshCache:
    def __init__(self):
        self._cache: dict[Path, tuple[float, pv.PolyData]] = {}

    def get(self, path: Path) -> pv.PolyData:
        path = Path(path).resolve()
        mtime = path.stat().st_mtime
        cached = self._cache.get(path)
        if cached is None or cached[0] != mtime:
            cached = (mtime, pv.read(str(path)))
            self._cache[path] = cached
        return cached[1]


CACHE = MeshCache()


def render_scene(plotter: pv.BasePlotter, scene: Scene, show_frames: bool = True, show_context: bool = True,
                 transparent: bool = False, collision: bool = False) -> list[str]:
    """Adds the scene's actors to ``plotter`` and returns messages for the user.
    ``collision`` shows the collision meshes instead of the visual ones."""
    messages: list[str] = []
    if scene.error:
        messages.append(f"<b style='color:#c00'>{scene.error}</b>")
    kind = "collision" if collision else "visual"
    sizes: list[float] = []
    for mesh in scene.meshes:
        if mesh.kind != kind or (mesh.role == "context" and not show_context):
            continue
        try:
            poly = CACHE.get(mesh.path).transform(mesh.transform, inplace=False)
        except Exception as exc:  # noqa: BLE001 - reported in the viewer
            messages.append(f"Cannot load {mesh.path.name}: {exc}")
            continue
        if mesh.role == "highlight":
            color, opacity = HIGHLIGHT_RGB, 0.6 if transparent else 1.0
        elif mesh.role == "secondary":
            color, opacity = SECONDARY_RGB, 0.6 if transparent else 1.0
        else:
            color = tuple(0.55 + 0.35 * c for c in mesh.rgba[:3])
            opacity = 0.3 if transparent else min(scene.context_opacity, mesh.rgba[3])
        plotter.add_mesh(poly, color=color, opacity=opacity, specular=0.2, show_edges=collision,
                         edge_color="#333333" if collision else None)
        box = np.array(poly.bounds).reshape(3, 2)
        sizes.append(float(np.linalg.norm(box[:, 1] - box[:, 0])))

    # Axis length from the whole scene (not the selected part) so it does not jump between configurations
    length = float(np.clip(max(sizes) * 0.12, 0.005, 0.04)) if sizes else 0.02
    if scene.root:
        _draw_frame(plotter, f"{scene.root} (reference)", np.eye(4), length * 1.5, line_width=6)
    if show_frames:
        for frame in scene.frames:
            if frame.name != scene.root:
                _draw_frame(plotter, frame.name, frame.transform, length)

    overlay = scene.title or ""
    if collision:
        overlay += "  [collision geometry]"
        shown = {m.link for m in scene.meshes if m.kind == "collision"}
        missing = sorted({m.link for m in scene.meshes if m.kind == "visual" and m.role != "context"} - shown)
        if missing:
            messages.append("No collision geometry: " + ", ".join(missing))
    if scene.root:
        overlay += f"\nReference frame: {scene.root}"
    if overlay.strip():
        plotter.add_text(overlay.strip(), position="upper_left", font_size=10, color="black", name="scene_title")

    if any(m.preview and m.kind == kind for m in scene.meshes):
        messages.insert(0, "<i>Preview of the new component (not imported yet)</i>")
    messages.extend(scene.warnings)
    return messages


def reset_camera(plotter: pv.BasePlotter, scene: Scene | None) -> None:
    direction = scene.camera if scene is not None else (1.0, 1.0, 1.0)
    plotter.view_vector(direction, viewup=(0.0, 0.0, 1.0))
    plotter.reset_camera()


def _draw_frame(plotter: pv.BasePlotter, name: str, tf: np.ndarray, length: float, line_width: int = 4) -> None:
    origin = tf[:3, 3]
    for axis in range(3):
        plotter.add_mesh(pv.Line(origin, origin + tf[:3, axis] * length), color=AXIS_RGB[axis],
                         line_width=line_width)
    plotter.add_point_labels([origin], [name], font_size=11, point_size=6, point_color="black",
                             shape_opacity=0.25, always_visible=True)
