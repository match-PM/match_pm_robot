"""Locations of everything the importer reads or writes.

Only the path to the match_pm_robot repository is required. The SmarAct hexapod
description is searched next to it (``<parent>/smarpod_model/smaract_hexapod_description``)
unless given explicitly. The real-hardware bringup file is optional.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


class RepoError(RuntimeError):
    pass


REQUIRED_FILES = (
    "pm_robot_description/urdf/pm_robot_main.xacro",
    "pm_robot_description/urdf/urdf_configs/schunk_vacuum_tools.yaml",
    "pm_robot_bringup/config/pm_robot_bringup_config.yaml",
)


@dataclass(frozen=True)
class RepoPaths:
    pm_robot: Path
    smarpod: Path | None = None
    real_hw_bringup: Path | None = None

    # ---------------------------------------------------------- factories
    @classmethod
    def create(cls, pm_robot_repo: str | Path, smarpod_description: str | Path | None = None,
               real_hw_bringup: str | Path | None = None) -> "RepoPaths":
        repo = Path(pm_robot_repo).expanduser().resolve()
        missing = [f for f in REQUIRED_FILES if not (repo / f).is_file()]
        if missing:
            raise RepoError(f"'{repo}' does not look like the match_pm_robot repository "
                            f"(missing: {', '.join(missing)})")
        smarpod = Path(smarpod_description).expanduser().resolve() if smarpod_description else None
        if smarpod is None:
            smarpod = cls.find_smarpod(repo)
        elif not (smarpod / "urdf" / "smaract_hexapod_macro.xacro").is_file():
            raise RepoError(f"'{smarpod}' is not a smaract_hexapod_description package")
        real = Path(real_hw_bringup).expanduser().resolve() if real_hw_bringup else None
        if real is not None and not real.is_file():
            raise RepoError(f"Real-hardware bringup file '{real}' does not exist")
        return cls(repo, smarpod, real)

    @staticmethod
    def find_smarpod(pm_robot_repo: Path) -> Path | None:
        candidates = [
            pm_robot_repo.parent / "smarpod_model" / "smaract_hexapod_description",
            pm_robot_repo / "smarpod_model" / "smaract_hexapod_description",
            pm_robot_repo.parent / "smaract_hexapod_description",
        ]
        for cand in candidates:
            if (cand / "urdf" / "smaract_hexapod_macro.xacro").is_file():
                return cand.resolve()
        return None

    # ------------------------------------------------------------- packages
    @property
    def description(self) -> Path:
        return self.pm_robot / "pm_robot_description"

    @property
    def bringup_pkg(self) -> Path:
        return self.pm_robot / "pm_robot_bringup"

    @property
    def has_smarpod(self) -> bool:
        return self.smarpod is not None

    def package_paths(self) -> dict[str, Path]:
        pkgs = {
            "pm_robot_description": self.description,
            "pm_robot_bringup": self.bringup_pkg,
        }
        if self.smarpod is not None:
            pkgs["smaract_hexapod_description"] = self.smarpod
        return pkgs

    # ---------------------------------------------------------------- files
    @property
    def main_xacro(self) -> Path:
        return self.description / "urdf" / "pm_robot_main.xacro"

    @property
    def bringup_config(self) -> Path:
        return self.bringup_pkg / "config" / "pm_robot_bringup_config.yaml"

    @property
    def calibration_file(self) -> Path:
        return self.description / "calibration_config" / "pm_robot_joint_calibration.yaml"

    @property
    def urdf_configs(self) -> Path:
        return self.description / "urdf" / "urdf_configs"

    @property
    def calibration_frames_dir(self) -> Path:
        return self.urdf_configs / "calibration_frame_dictionaries"

    @property
    def meshes(self) -> Path:
        return self.description / "meshes"

    def config(self, name: str) -> Path:
        return self.urdf_configs / name

    @property
    def smarpod_chucks_config(self) -> Path:
        self._need_smarpod()
        return self.smarpod / "urdf" / "chucks_urdf_config.yaml"

    @property
    def smarpod_chucks_center_config(self) -> Path:
        self._need_smarpod()
        return self.smarpod / "urdf" / "chucks_center_urdf_config.yaml"

    @property
    def smarpod_chucks_meshes(self) -> Path:
        self._need_smarpod()
        return self.smarpod / "meshes" / "chucks"

    @property
    def smarpod_chucks_center_meshes(self) -> Path:
        self._need_smarpod()
        return self.smarpod / "meshes" / "chucks_center"

    def _need_smarpod(self) -> None:
        if self.smarpod is None:
            raise RepoError("The smarpod model (smaract_hexapod_description) was not found")

    def bringup_files(self) -> list[Path]:
        files = [self.bringup_config]
        if self.real_hw_bringup is not None and self.real_hw_bringup.resolve() != self.bringup_config.resolve():
            files.append(self.real_hw_bringup)
        return files
