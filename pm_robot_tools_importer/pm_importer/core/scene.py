"""Builds what the viewer shows: meshes and frames of one part of the robot.

The real xacro files are evaluated (calibration offsets set to zero) with a bringup
configuration in which the component of interest is selected. Pending changes of a
ChangeSet are applied virtually, so a new component can be previewed before import.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np
import yaml

from .changeset import ChangeSet
from .components import ViewSpec
from .repo import RepoPaths
from .urdf_model import UrdfModel
from .xacro_lite import XacroError, XacroLite, ZeroCalibration

BRINGUP_SENTINEL = "__bringup__"


@dataclass
class SceneMesh:
    link: str
    path: Path
    transform: np.ndarray       # mesh file coordinates -> view root, includes scale
    rgba: tuple[float, float, float, float]
    role: str                   # 'highlight', 'secondary' or 'context'
    preview: bool = False       # mesh comes from a file that is not imported yet
    kind: str = "visual"        # 'visual' or 'collision'


@dataclass
class SceneFrame:
    name: str
    transform: np.ndarray


@dataclass
class Scene:
    title: str = ""
    root: str = ""                # reference frame: every pose is relative to this link
    meshes: list[SceneMesh] = field(default_factory=list)
    frames: list[SceneFrame] = field(default_factory=list)
    error: str | None = None
    warnings: list[str] = field(default_factory=list)
    camera: tuple[float, float, float] = (1.0, 1.0, 1.0)
    context_opacity: float = 1.0


class SceneBuilder:
    def __init__(self, repo: RepoPaths):
        self.repo = repo

    def build_model(self, select: Callable[[dict], None] | None = None,
                    changeset: ChangeSet | None = None) -> tuple[UrdfModel, list[str]]:
        texts = changeset.preview_texts() if changeset else {}
        texts = {Path(p).resolve(): t for p, t in texts.items()}

        def read_yaml(path: Path):
            resolved = path.resolve()
            if resolved in texts:
                return yaml.safe_load(texts[resolved]) or {}
            with open(resolved, encoding="utf-8") as fh:
                return yaml.safe_load(fh) or {}

        bringup = copy.deepcopy(read_yaml(self.repo.bringup_config))
        if select is not None:
            select(bringup)

        def loader(path: Path):
            if str(path) == BRINGUP_SENTINEL:
                return copy.deepcopy(bringup)
            if path.name == self.repo.calibration_file.name:
                return ZeroCalibration()
            if path.resolve() == self.repo.bringup_config.resolve():
                return copy.deepcopy(bringup)
            return read_yaml(path)

        xacro = XacroLite(self.repo.package_paths(),
                          {"launch_mode": "sim_HW", "hardware": "unity", "simulation": "true",
                           "bringup_config_file": BRINGUP_SENTINEL},
                          loader)
        robot = xacro.process_file(self.repo.main_xacro)
        return UrdfModel(robot, self.repo.package_paths()), sorted(set(xacro.warnings))

    def build(self, view: ViewSpec, select: Callable[[dict], None] | None = None,
              changeset: ChangeSet | None = None, title: str = "") -> Scene:
        scene = Scene(title=title, root=view.root, camera=view.camera, context_opacity=view.context_opacity)
        try:
            model, warnings = self.build_model(select, changeset)
        except (XacroError, KeyError, ValueError, OSError, TypeError) as exc:
            scene.error = f"Could not evaluate the robot description: {exc}"
            return scene
        scene.warnings.extend(w for w in warnings if "simulation" not in w)
        if not model.has_link(view.root):
            scene.error = f"Link '{view.root}' is not part of the robot model for this selection"
            return scene

        virtual = changeset.virtual_files() if changeset else {}
        links = view.links if view.links is not None else model.subtree(view.root)
        for name in links:
            if not model.has_link(name) or any(name.startswith(p) for p in view.exclude_prefixes):
                continue
            try:
                link_tf = model.transform(view.root, name) if name != view.root else np.eye(4)
            except KeyError:
                continue
            role = ("highlight" if name in view.highlight else
                    "secondary" if name in view.secondary else "context")
            link = model.links[name]
            for kind, geometries in (("visual", link.visuals), ("collision", link.collisions)):
                for geometry in geometries:
                    if geometry.mesh is None:
                        continue
                    path, scale, preview = geometry.mesh, np.array(geometry.scale, dtype=float), False
                    source = virtual.get(path.resolve())
                    if source is not None:
                        path, preview = source.src, True
                        scale = scale * source.scale
                    if not path.is_file():
                        what = "Mesh" if kind == "visual" else "Collision mesh"
                        scene.warnings.append(f"{what} of '{name}' not found: {path}")
                        continue
                    tf = link_tf @ geometry.origin @ np.diag([*scale, 1.0])
                    scene.meshes.append(SceneMesh(name, path, tf, geometry.rgba, role, preview, kind))

        for frame in view.frames:
            if model.has_link(frame):
                try:
                    scene.frames.append(SceneFrame(frame, model.transform(view.root, frame)))
                except KeyError:
                    pass
        if not any(m.role != "context" and m.kind == "visual" for m in scene.meshes) and view.highlight:
            scene.warnings.append("The selected component has no mesh in this configuration")
        return scene
