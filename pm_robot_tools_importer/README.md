# PM Robot Tools Importer

A desktop app (PyQt6 + pyvista) for viewing and adding the exchangeable hardware of the PM robot:
vacuum tools and tips, parallel gripper jaws, dispense needles, gonio chucks, smarpod chucks and
confocal sensor head variants.

**It runs without ROS.** It reads the real xacro files of `pm_robot_description` with a small built-in
xacro evaluator, so the 3D view shows each part where ROS would place it. Calibration offsets are set to
zero and all joints are at zero.

## Installation

```bash
cd pm_robot_tools_importer
python -m pip install -r requirements.txt
python run_importer.py
```

On the first start the app asks for:

| Setting | Required | Meaning |
|---|---|---|
| `match_pm_robot` repository | yes | the root of this repository |
| `smaract_hexapod_description` | no | by default the app looks next to the repo (`../smarpod_model/smaract_hexapod_description`). If it can't find it, the Smarpod tab is turned off. |
| Real-hardware bringup file | no | the `pm_robot_bringup_config.yaml` the robot actually uses (see `pm_robot_description/calibration_config/pm_robot_path_real_HW.yaml`). If it isn't set, **every import warns you** that only the bringup file in the repository is updated. |

The settings are stored in `%APPDATA%/pm_robot_tools_importer/settings.json` (Linux: `~/.config/...`) and
can be changed under *File → Settings*.

## Tabs

| Tab | Shows | Add |
|---|---|---|
| Tools | vacuum tools (holder + tip), parallel grippers (1 jaw / 2 jaws), dispense needles 1K/2K, each together with the tool changer | new vacuum tool, new tip for an existing vacuum tool, new jaws for an existing gripper, new dispense needle |
| Goniometer | left/right gonio with the chuck and the part spawn frames | new chuck |
| Measurement | confocal sensor head variants on the tool head | new variant |
| Smarpod | only the hexapod with chuck / center chuck and the spawn frames | new chuck / center chuck |

The list shows every configuration that is in the config file or in the bringup file. If an entry is in
only one of them, or a referenced STL or calibration file is missing, the *Status* column says so. *File →
Consistency report* lists all such problems at once.

Viewer colours: orange = selected component, blue = second part (tip, jaw 2, other chuck), grey =
surroundings. The axes show the relevant frames (x red, y green, z blue).
*Collision* shows the collision meshes instead of the visual ones, with their triangle edges. This is also
available in the preview of the add dialogs, to check a separate collision STL before importing it.

## Adding a component

Each *Add…* dialog has a live 3D preview on the right. The new STL is shown where ROS will place it, so a
wrongly exported STL frame shows up before anything is written. The frame conventions:

* **Vacuum tool / tip:** origin at the tool TCP (the tip end), axes parallel to the tool changer. The TCP
  offset is the distance below the tool changer flange.
* **Jaws:** the same frame as the existing jaws of that gripper (`Tool_Parallel_Gripper_Jaw_1/2_Point`).
* **Chucks:** the same frame as the existing chucks of that station. Spawn offsets are drawn as frames.
* **Dispense needle:** origin at the needle mount. The TCP offset is the distance to the needle tip.

Lengths are entered in mm and written to the configs in m. STLs that look like they were exported in mm
(larger than 0.5 m) are detected and can be converted on import.

**Inertia** offers two options:
* *Copy from existing entry* (default): safe for Gazebo.
* *Compute from STL*: uses a given mass and a homogeneous body. The diagonal values are raised to a
  minimum (default 1e-5 kg m²), because very small inertias make Gazebo unstable.

*Import…* shows the full list of changes first. An import then:

1. copies the STL(s) into the mesh folder the xacro loads them from
   (for jaws, that folder is read from the gripper's xacro file),
2. adds the entry to the config file (`urdf/urdf_configs/*.yaml`, or for smarpod chucks
   `smaract_hexapod_description/urdf/chucks*_urdf_config.yaml`),
3. adds the name to the *available* list in the repository bringup file and, if it is set, in the
   real-hardware bringup file,
4. creates a minimal calibration frame file `CF_<name>.json` for tips and jaws (an existing file is kept).

`use_*` selections are never changed. Config files are edited by inserting text, so the rest of each file
(comments, spacing, line endings) stays byte-identical. Every edit is checked by parsing the file again.
If anything fails, all files written so far are restored. Review the result with `git diff` and commit it
yourself, in both `match_pm_robot` and `smarpod_model`.

After an import, regenerate `pm_robot_unity.urdf` and its manifest on a machine with ROS
(`pm_robot_description/urdf/generate_unity_urdf.py`).

## Renaming a component

Select an entry (tool, tip, gripper, jaw set, chuck, dispense needle or confocal config) and click
**Rename selected…**. The rename changes:

- the key of the entry in its config file (the rest of the file stays byte-identical),
- the entries in the lists and the matching `use_*` selection in the repository bringup file and,
  if configured, in the real-hardware bringup file,
- for tips and jaws, optionally the calibration file `CF_<old>.json` -> `CF_<new>.json` together with
  `calibration_file_name`. This happens only if the entry follows that naming and no other entry uses the
  same file; otherwise the file is kept.

A tip or jaw set that is listed under several tools is renamed only for the selected tool.
STL files keep their names. Before anything is written, the confirmation lists every other file that still
mentions the old name (Unity URDF, launch files, code, docs), so you can check them yourself.

## Code structure

```
pm_importer/
  core/                    # no Qt: can be used from scripts and tests
    repo.py                # paths of repo, smarpod package, bringup files
    xacro_lite.py          # ROS-free evaluator for the xacro subset used here
    urdf_model.py          # kinematic tree + forward kinematics (joints at zero)
    components.py          # everything repository-specific: files, bringup keys, view roots
    catalog.py             # available components + consistency checks
    scene.py               # meshes/frames of one view, optionally with a pending ChangeSet
    importer.py            # ComponentImporter.plan_*() -> ChangeSet
    renamer.py             # ComponentRenamer.plan_rename(RenameTarget, new_name) -> ChangeSet
    references.py          # where a name is still mentioned in the repositories
    changeset.py           # copies/moves/edits/new files; prepare, preview, apply with rollback
    yaml_io.py             # text insertion/key rename (configs) and ruamel round-trip (bringup)
    inertia.py, mesh_check.py, calibration_template.py, settings.py
  gui/                     # PyQt6 via qtpy
    main_window.py, tabs.py, dialogs.py, widgets.py, viewer.py, render.py
```

The importer can also be used without the GUI, for example:

```python
from pm_importer.core.repo import RepoPaths
from pm_importer.core.importer import ComponentImporter, ChuckSpec, MeshSource

repo = RepoPaths.create("path/to/match_pm_robot", real_hw_bringup="path/to/bringup.yaml")
cs = ComponentImporter(repo).plan_chuck(ChuckSpec("gonio_left", "Chuck_New", MeshSource("Chuck_New.STL"),
                                                  spawn=[(0.03, 0.0, 0.07)]))
print("\n".join(cs.describe()))
cs.apply()
```

## Tests

```bash
python -m pytest tests
```

The tests read the real repository and write only to temporary copies.

## Limitations

* `xacro_lite` supports what the PM robot xacros use (`property`, `if`/`unless`, `include`, `macro`,
  `arg`, `$(find)`, `$(arg)`, `$(env)`, `load_yaml`). If a new xacro uses other features, the viewer
  shows an error message instead of the model.
* The view ignores calibration offsets and always shows joints at zero (the hexapod in its home pose).
* New *grippers* and new *gonio/smarpod stations* can't be added, only components for the existing ones.
