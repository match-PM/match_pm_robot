import difflib
import shutil

import pytest
import yaml

from pm_importer.core import components as C
from pm_importer.core.catalog import Catalog
from pm_importer.core.importer import ImportValidationError
from pm_importer.core.renamer import ComponentRenamer, RenameTarget
from pm_importer.core.repo import RepoPaths
from pm_importer.core.scene import SceneBuilder


def _changed_lines(before: str, after: str) -> list[str]:
    return [line for line in difflib.ndiff(before.splitlines(), after.splitlines()) if line[:2] in ("- ", "+ ")]


def _bringup(repo):
    return yaml.safe_load(repo.bringup_config.read_text(encoding="utf-8"))


def test_rename_selected_vacuum_tool(repo_copy):
    bringup = _bringup(repo_copy)
    tool = bringup["pm_robot_tools"]["pm_robot_vacuum_tools"]["use_tool"]
    config = C.vacuum_config(repo_copy)
    before_cfg, before_bu = config.read_text(encoding="utf-8"), repo_copy.bringup_config.read_text(encoding="utf-8")

    cs = ComponentRenamer(repo_copy).plan_rename(RenameTarget("vacuum_tool", tool), "Renamed_Tool")
    cs.apply()

    cfg_diff = _changed_lines(before_cfg, config.read_text(encoding="utf-8"))
    assert cfg_diff == [f"- {tool}:", "+ Renamed_Tool:"]
    bu_diff = _changed_lines(before_bu, repo_copy.bringup_config.read_text(encoding="utf-8"))
    assert all(tool in line or "Renamed_Tool" in line for line in bu_diff)
    section = _bringup(repo_copy)["pm_robot_tools"]["pm_robot_vacuum_tools"]
    assert section["use_tool"] == "Renamed_Tool"
    assert "Renamed_Tool" in [t["tool_name"] for t in section["availabe_tools"]]

    item = next(t for t in Catalog(repo_copy).vacuum_tools() if t.name == "Renamed_Tool")
    assert item.in_config and item.in_bringup
    tip = item.children[0].name
    scene = SceneBuilder(repo_copy).build(C.VACUUM_VIEW, lambda b: C.select_vacuum(b, "Renamed_Tool", tip))
    assert scene.error is None


def test_rename_tip_renames_unique_calibration_file(repo_copy):
    cal_dir = repo_copy.calibration_frames_dir
    assert (cal_dir / "CF_Tip_Lens_12_7.json").is_file()
    cs = ComponentRenamer(repo_copy).plan_rename(
        RenameTarget("vacuum_tip", "Tip_Lens_12_7", parent="Schunk_Lens_Gripper"), "Tip_Lens_12_7_new")
    cs.apply()
    assert not (cal_dir / "CF_Tip_Lens_12_7.json").exists()
    assert (cal_dir / "CF_Tip_Lens_12_7_new.json").is_file()
    tool = next(t for t in Catalog(repo_copy).vacuum_tools() if t.name == "Schunk_Lens_Gripper")
    tip = tool.child("Tip_Lens_12_7_new")
    assert tip is not None and tip.in_bringup
    assert not any("calibration" in issue for issue in tip.issues)  # (meshes are not copied in tests)
    assert tip.config["calibration_file_name"] == "CF_Tip_Lens_12_7_new.json"


def test_rename_tip_keeps_shared_calibration_file_and_other_tools(repo_copy):
    cfg_before = yaml.safe_load(C.vacuum_config(repo_copy).read_text(encoding="utf-8"))
    sharing = [t for t, e in cfg_before.items() if "Tip_Siemens_Vacuum_Array" in e]
    assert len(sharing) > 1
    target_tool = sharing[0]
    cs = ComponentRenamer(repo_copy).plan_rename(
        RenameTarget("vacuum_tip", "Tip_Siemens_Vacuum_Array", parent=target_tool), "Tip_Array_V2")
    assert any("used by" in w for w in cs.warnings)
    assert not cs.moves
    cs.apply()
    cfg = yaml.safe_load(C.vacuum_config(repo_copy).read_text(encoding="utf-8"))
    assert "Tip_Array_V2" in cfg[target_tool]
    for other in sharing[1:]:
        assert "Tip_Siemens_Vacuum_Array" in cfg[other]
    tools = _bringup(repo_copy)["pm_robot_tools"]["pm_robot_vacuum_tools"]["availabe_tools"]
    for item in tools:
        if item["tool_name"] == target_tool:
            assert "Tip_Array_V2" in item["availabe_tips"]
        elif item["tool_name"] in sharing:
            assert "Tip_Siemens_Vacuum_Array" in item["availabe_tips"]


def test_rename_selected_jaw(repo_copy):
    section = _bringup(repo_copy)["pm_robot_tools"]["pm_robot_tool_parallel_gripper_1_jaw"]
    tool, jaw = section["use_tool"], section["use_jaw_type"]
    ComponentRenamer(repo_copy).plan_rename(RenameTarget("jaw", jaw, parent=tool, kind="1_jaw"), "Jaw_Renamed").apply()
    section = _bringup(repo_copy)["pm_robot_tools"]["pm_robot_tool_parallel_gripper_1_jaw"]
    assert section["use_jaw_type"] == "Jaw_Renamed"
    gripper = next(g for g in Catalog(repo_copy).grippers("1_jaw") if g.name == tool)
    assert gripper.child("Jaw_Renamed").in_bringup
    assert gripper.child(jaw) is None


def test_rename_gripper(repo_copy):
    gripper = next(g for g in Catalog(repo_copy).grippers("2_jaws") if g.in_config and g.in_bringup)
    ComponentRenamer(repo_copy).plan_rename(RenameTarget("gripper", gripper.name, kind="2_jaws"), "MPG_Renamed").apply()
    renamed = next(g for g in Catalog(repo_copy).grippers("2_jaws") if g.name == "MPG_Renamed")
    assert renamed.in_config and renamed.in_bringup and not renamed.issues
    assert [c.name for c in renamed.children] == [c.name for c in gripper.children]


@pytest.mark.parametrize("kind", ["gonio_left", "smarpod"])
def test_rename_chuck(repo_copy, kind):
    spec = C.CHUCKS[kind]
    if spec.needs_smarpod and not repo_copy.has_smarpod:
        pytest.skip("smarpod model not available")
    current = _bringup(repo_copy)[spec.bringup_section][spec.use_key]
    if current == "empty":
        current = next(c.name for c in Catalog(repo_copy).chucks(kind) if c.in_config and c.name != "empty")
    ComponentRenamer(repo_copy).plan_rename(RenameTarget("chuck", current, kind=kind), "Chuck_Renamed").apply()
    item = next(c for c in Catalog(repo_copy).chucks(kind) if c.name == "Chuck_Renamed")
    assert item.in_config and item.in_bringup
    assert current not in [c.name for c in Catalog(repo_copy).chucks(kind)]


def test_rename_dispenser_tip_and_confocal(repo_copy):
    renamer = ComponentRenamer(repo_copy)
    tip = next(t.name for t in Catalog(repo_copy).dispenser_tips("1K") if t.name != "empty" and t.in_bringup)
    renamer.plan_rename(RenameTarget("dispenser_tip", tip, kind="1K"), "Dis_Tip_Renamed").apply()
    assert any(t.name == "Dis_Tip_Renamed" and t.in_bringup for t in Catalog(repo_copy).dispenser_tips("1K"))
    assert any(t.name == tip for t in Catalog(repo_copy).dispenser_tips("2K"))  # 2K untouched
    head = _bringup(repo_copy)["confocal_sensor_head"]["use_config"]
    renamer.plan_rename(RenameTarget("confocal", head), "distance_sensor_renamed").apply()
    assert _bringup(repo_copy)["confocal_sensor_head"]["use_config"] == "distance_sensor_renamed"


def test_rename_updates_real_hw_bringup(repo_copy, tmp_path):
    real = tmp_path / "real_bringup.yaml"
    shutil.copyfile(repo_copy.bringup_config, real)
    repo = RepoPaths.create(repo_copy.pm_robot, repo_copy.smarpod, real)
    chuck = next(c.name for c in Catalog(repo).chucks("gonio_right") if c.in_bringup)
    cs = ComponentRenamer(repo).plan_rename(RenameTarget("chuck", chuck, kind="gonio_right"), "Chuck_Real_Renamed")
    assert not cs.real_hw_bringup_missing
    cs.apply()
    data = yaml.safe_load(real.read_text(encoding="utf-8"))
    assert "Chuck_Real_Renamed" in data["pm_robot_gonio_right"]["availabe_chucks"]


def test_rename_validation(repo_copy):
    renamer = ComponentRenamer(repo_copy)
    chucks = [c.name for c in Catalog(repo_copy).chucks("gonio_left") if c.in_config]
    with pytest.raises(ImportValidationError):
        renamer.plan_rename(RenameTarget("chuck", chucks[0], kind="gonio_left"), chucks[1])
    with pytest.raises(ImportValidationError):
        renamer.plan_rename(RenameTarget("chuck", chucks[0], kind="gonio_left"), "bad name")
    with pytest.raises(ImportValidationError):
        renamer.plan_rename(RenameTarget("chuck", "does_not_exist", kind="gonio_left"), "Whatever")
    with pytest.raises(ImportValidationError):
        renamer.plan_rename(RenameTarget("chuck", "empty", kind="smarpod"), "Whatever")


def test_remaining_references_are_reported(repo_copy):
    chuck = next(c.name for c in Catalog(repo_copy).chucks("gonio_left") if c.in_bringup)
    manifest = repo_copy.description / "urdf" / "pm_robot_unity_manifest.json"
    if chuck not in manifest.read_text(encoding="utf-8"):
        pytest.skip("chuck not in the unity manifest")
    cs = ComponentRenamer(repo_copy).plan_rename(RenameTarget("chuck", chuck, kind="gonio_left"), "Chuck_X")
    report = next(w for w in cs.warnings if "still mentioned" in w)
    assert "pm_robot_unity_manifest.json" in report
    assert "gonio_left_chuck_config.yaml" not in report  # updated by the rename itself
