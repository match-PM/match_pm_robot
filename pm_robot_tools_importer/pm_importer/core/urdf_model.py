"""Kinematic tree of an evaluated URDF and forward kinematics with all joints at zero."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

DEFAULT_RGBA = (0.75, 0.75, 0.75, 1.0)


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def make_transform(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)) -> np.ndarray:
    tf = np.eye(4)
    tf[:3, :3] = rpy_to_matrix(*rpy)
    tf[:3, 3] = xyz
    return tf


def _floats(text: str | None, count: int = 3, default: float = 0.0) -> tuple[float, ...]:
    if not text:
        return (default,) * count
    values = [float(v) for v in text.split()]
    if len(values) != count:
        raise ValueError(f"Expected {count} numbers, got '{text}'")
    return tuple(values)


def _origin(elem: ET.Element | None) -> np.ndarray:
    if elem is None:
        return np.eye(4)
    return make_transform(_floats(elem.get("xyz")), _floats(elem.get("rpy")))


@dataclass
class Visual:
    mesh: Path | None
    origin: np.ndarray
    scale: tuple[float, float, float]
    rgba: tuple[float, float, float, float]
    material: str | None
    primitive: str | None = None  # box / cylinder / sphere (not rendered from meshes)


@dataclass
class Link:
    name: str
    visuals: list[Visual] = field(default_factory=list)
    collisions: list[Visual] = field(default_factory=list)  # same structure; rgba taken from the visual


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray


def resolve_mesh_uri(uri: str, package_paths: dict[str, Path]) -> Path:
    if uri.startswith("package://"):
        pkg, _, rest = uri[len("package://"):].partition("/")
        if pkg not in package_paths:
            raise ValueError(f"Unknown package in mesh URI '{uri}'")
        return package_paths[pkg] / rest
    if uri.startswith("file://"):
        rest = uri[len("file://"):]
        # file:///C:/... and file://C:/... (Windows) as well as file:///home/...
        if len(rest) > 2 and rest[0] == "/" and rest[2] == ":":
            rest = rest[1:]
        return Path(rest)
    return Path(uri)


def _geometries(lel: ET.Element, tag: str, materials: dict, package_paths: dict[str, Path],
                default_rgba: tuple[float, float, float, float] = DEFAULT_RGBA) -> list[Visual]:
    """<visual> or <collision> elements of a link."""
    result = []
    for vel in lel.findall(tag):
        geom = vel.find("geometry")
        if geom is None:
            continue
        mat_el = vel.find("material")
        mat_name = mat_el.get("name") if mat_el is not None else None
        rgba = default_rgba
        if mat_el is not None:
            color = mat_el.find("color")
            if color is not None and color.get("rgba"):
                rgba = _floats(color.get("rgba"), 4)
            elif mat_name in materials:
                rgba = materials[mat_name]
        mesh_el = geom.find("mesh")
        if mesh_el is not None:
            scale = _floats(mesh_el.get("scale"), 3, 1.0)
            result.append(Visual(resolve_mesh_uri(mesh_el.get("filename"), package_paths),
                                 _origin(vel.find("origin")), scale, rgba, mat_name))
        else:
            prim = next((c.tag for c in geom), None)
            result.append(Visual(None, _origin(vel.find("origin")), (1, 1, 1), rgba, mat_name, prim))
    return result


class UrdfModel:
    def __init__(self, robot: ET.Element, package_paths: dict[str, Path]):
        self.links: dict[str, Link] = {}
        self.joints: dict[str, Joint] = {}
        self.child_joint: dict[str, Joint] = {}  # child link -> joint
        self.children: dict[str, list[Joint]] = {}
        materials: dict[str, tuple[float, float, float, float]] = {}

        for mat in robot.findall("material"):
            color = mat.find("color")
            if mat.get("name") and color is not None and color.get("rgba"):
                materials[mat.get("name")] = _floats(color.get("rgba"), 4)

        for lel in robot.findall("link"):
            link = Link(lel.get("name"))
            link.visuals = _geometries(lel, "visual", materials, package_paths)
            link_rgba = link.visuals[0].rgba if link.visuals else DEFAULT_RGBA
            link.collisions = _geometries(lel, "collision", materials, package_paths, link_rgba)
            # Links can be defined twice by xacro (last one wins like in robot_state_publisher)
            self.links[link.name] = link

        for jel in robot.findall("joint"):
            parent = jel.find("parent")
            child = jel.find("child")
            if parent is None or child is None:
                continue
            joint = Joint(jel.get("name"), jel.get("type", "fixed"), parent.get("link"), child.get("link"),
                          _origin(jel.find("origin")))
            self.joints[joint.name] = joint
            self.child_joint[joint.child] = joint
            self.children.setdefault(joint.parent, []).append(joint)

    # ----------------------------------------------------------------------
    def has_link(self, name: str) -> bool:
        return name in self.links

    def subtree(self, root: str) -> list[str]:
        """Link names below (and including) ``root`` in depth-first order."""
        if root not in self.links:
            raise KeyError(f"Link '{root}' is not part of the model")
        order, stack = [], [root]
        while stack:
            name = stack.pop()
            order.append(name)
            stack.extend(j.child for j in reversed(self.children.get(name, [])))
        return order

    def transform(self, root: str, link: str) -> np.ndarray:
        """Pose of ``link`` relative to ``root`` with every movable joint at zero."""
        tf = np.eye(4)
        current = link
        while current != root:
            joint = self.child_joint.get(current)
            if joint is None:
                raise KeyError(f"Link '{link}' is not below '{root}'")
            tf = joint.origin @ tf
            current = joint.parent
        return tf

    def path_to_root(self, link: str) -> list[str]:
        path = [link]
        while path[-1] in self.child_joint:
            path.append(self.child_joint[path[-1]].parent)
        return path
