"""Inertial parameters for new links: computed from the STL or copied from an existing entry.

Gazebo becomes unstable with very small inertia values, therefore computed values
are raised to a configurable minimum on the diagonal.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

DEFAULT_MIN_INERTIA = 1e-5  # kg m^2, similar to the smallest values in the existing configs
INERTIA_KEYS = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")


@dataclass
class Inertial:
    xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mass: float = 0.01
    ixx: float = DEFAULT_MIN_INERTIA
    ixy: float = 0.0
    ixz: float = 0.0
    iyy: float = DEFAULT_MIN_INERTIA
    iyz: float = 0.0
    izz: float = DEFAULT_MIN_INERTIA
    source: str = "default"

    def to_config(self, origin_style: str) -> dict:
        """origin_style 'plain' -> xyz/rpy keys, 'inertia' -> inertia_xyz/inertia_rpy keys."""
        from .yaml_io import fmt_num
        prefix = "" if origin_style == "plain" else "inertia_"
        out = {
            f"{prefix}xyz": " ".join(fmt_num(v) for v in self.xyz),
            f"{prefix}rpy": " ".join(fmt_num(v) for v in self.rpy),
            "mass": self.mass,
        }
        for key in INERTIA_KEYS:
            out[f"inertia_{key}"] = getattr(self, key)
        return out


def from_config(entry: dict, source: str = "copied") -> Inertial:
    """Read inertial values of an existing config entry (both key styles supported)."""
    def vec(*keys):
        for key in keys:
            if key in entry:
                return tuple(float(v) for v in str(entry[key]).split())
        return (0.0, 0.0, 0.0)

    return Inertial(
        xyz=vec("xyz", "inertia_xyz"),
        rpy=vec("rpy", "inertia_rpy"),
        mass=float(entry.get("mass", 0.01)),
        **{k: float(entry.get(f"inertia_{k}", 0.0)) for k in INERTIA_KEYS},
        source=source,
    )


def from_mesh(path: Path, mass: float, scale: float = 1.0, min_inertia: float = DEFAULT_MIN_INERTIA) -> Inertial:
    """Inertia of the STL (assumed homogeneous) for the given mass, about its centre of mass."""
    import trimesh

    mesh = trimesh.load(Path(path), force="mesh")
    if scale != 1.0:
        mesh.apply_scale(scale)
    if mass <= 0:
        raise ValueError("Mass must be positive")
    volume = abs(mesh.volume)
    if not mesh.is_volume or volume <= 0:
        # Not watertight: approximate with the bounding box
        extents = mesh.bounding_box.extents
        com = mesh.bounding_box.centroid
        a, b, c = extents
        tensor = mass / 12.0 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])
        source = "bounding box (mesh not watertight)"
    else:
        mesh.density = mass / volume
        com = mesh.center_mass
        tensor = mesh.moment_inertia  # about the centre of mass, mesh axes
        source = "computed from mesh"
    tensor = np.array(tensor, dtype=float)
    raised = False
    for i in range(3):
        if tensor[i, i] < min_inertia:
            tensor[i, i] = min_inertia
            raised = True
    if raised:
        source += f", diagonal raised to >= {min_inertia:g}"
    return Inertial(
        xyz=tuple(float(v) for v in com), rpy=(0.0, 0.0, 0.0), mass=float(mass),
        ixx=float(tensor[0, 0]), ixy=float(tensor[0, 1]), ixz=float(tensor[0, 2]),
        iyy=float(tensor[1, 1]), iyz=float(tensor[1, 2]), izz=float(tensor[2, 2]),
        source=source,
    )
