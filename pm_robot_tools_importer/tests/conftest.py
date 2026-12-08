import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from pm_importer.core.repo import RepoPaths  # noqa: E402

REAL_REPO = HERE.parents[1]  # .../match_pm_robot


def _ignore_meshes(_dir, names):
    return [n for n in names if n.lower().endswith((".stl", ".dae")) or n in (".git", "__pycache__")]


@pytest.fixture(scope="session")
def real_repo() -> RepoPaths:
    return RepoPaths.create(REAL_REPO)


@pytest.fixture
def repo_copy(tmp_path, real_repo) -> RepoPaths:
    """Copy of the repositories without mesh files (fast); safe to modify."""
    pm = tmp_path / "match_pm_robot"
    for pkg in ("pm_robot_description", "pm_robot_bringup"):
        shutil.copytree(real_repo.pm_robot / pkg, pm / pkg, ignore=_ignore_meshes)
    smarpod = None
    if real_repo.smarpod is not None:
        smarpod = tmp_path / "smarpod_model" / "smaract_hexapod_description"
        shutil.copytree(real_repo.smarpod, smarpod, ignore=_ignore_meshes)
    return RepoPaths.create(pm, smarpod)


@pytest.fixture
def stl_factory(tmp_path):
    import trimesh

    def make(name: str, size=(0.01, 0.02, 0.03), offset=(0, 0, 0)) -> Path:
        path = tmp_path / "input" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        mesh = trimesh.creation.box(extents=size)
        mesh.apply_translation(np.array(offset, dtype=float))
        mesh.export(path)
        return path

    return make
