import shutil

import pytest
import yaml

from pm_importer.core import components as C
from pm_importer.core.catalog import Catalog
from pm_importer.core.changeset import ChangeSetError
from pm_importer.core.importer import (ChuckSpec, ComponentImporter, ConfocalSpec, DispenserTipSpec,
                                       ImportValidationError, JawSpec, MeshSource, Offsets, VacuumTipSpec,
                                       VacuumToolSpec)
from pm_importer.core.inertia import from_mesh
from pm_importer.core.repo import RepoPaths
from pm_importer.core.scene import SceneBuilder


def _lines(path):
    return path.read_text(encoding="utf-8").splitlines()


def _only_added(before, after):
    """True if ``after`` is ``before`` with lines inserted (order kept)."""
    it = iter(after)
    return all(any(line == other for other in it) for line in before)


def _vacuum_spec(stl_factory, name="Test_Vacuum_Tool"):
    return VacuumToolSpec(
        name=name,
        mesh=MeshSource(stl_factory("Test_Holder.STL", offset=(0, 0, 0.02))),
        tcp=Offsets(z=0.03),
        tip=VacuumTipSpec("Tip_Test", MeshSource(stl_factory("Test_Tip.STL", size=(0.004, 0.004, 0.01)))),
    )


def test_new_vacuum_tool(repo_copy, stl_factory):
    config = C.vacuum_config(repo_copy)
    before_cfg, before_bu = _lines(config), _lines(repo_copy.bringup_config)
    cs = ComponentImporter(repo_copy).plan_vacuum_tool(_vacuum_spec(stl_factory))
    assert cs.real_hw_bringup_missing
    cs.apply()

    assert _only_added(before_cfg, _lines(config))
    assert _only_added(before_bu, _lines(repo_copy.bringup_config))
    mesh_dir = C.vacuum_mesh_dir(repo_copy) / "Test_Vacuum_Tool"
    assert (mesh_dir / "Test_Holder.STL").is_file()
    assert (mesh_dir / "Tips" / "Test_Tip.STL").is_file()
    assert (repo_copy.calibration_frames_dir / "CF_Tip_Test.json").is_file()

    tool = next(t for t in Catalog(repo_copy).vacuum_tools() if t.name == "Test_Vacuum_Tool")
    assert tool.in_config and tool.in_bringup and not tool.issues
    assert tool.child("Tip_Test").in_bringup
    assert tool.config["tool_TCP_z_offset"] == "0.03"

    scene = SceneBuilder(repo_copy).build(C.VACUUM_VIEW,
                                          lambda b: C.select_vacuum(b, "Test_Vacuum_Tool", "Tip_Test"))
    tcp = next(f for f in scene.frames if f.name == "PM_Robot_Tool_TCP")
    assert tcp.transform[2, 3] == pytest.approx(-0.04542 - 0.03)
    assert {m.path.name for m in scene.meshes if m.role != "context"} == {"Test_Holder.STL", "Test_Tip.STL"}


def test_preview_before_import(repo_copy, stl_factory):
    spec = _vacuum_spec(stl_factory)
    cs = ComponentImporter(repo_copy).plan_vacuum_tool(spec)
    scene = SceneBuilder(repo_copy).build(C.VACUUM_VIEW, lambda b: C.select_vacuum(b, spec.name, "Tip_Test"),
                                          changeset=cs)
    assert scene.error is None
    previews = [m for m in scene.meshes if m.preview]
    assert {m.path for m in previews} == {spec.mesh.visual, spec.tip.mesh.visual}
    assert not (C.vacuum_mesh_dir(repo_copy) / spec.name).exists()


def test_preview_separate_collision_mesh(repo_copy, stl_factory):
    spec = _vacuum_spec(stl_factory)
    spec.tip.mesh.collision = stl_factory("Test_Tip_collision.STL", size=(0.005, 0.005, 0.01))
    cs = ComponentImporter(repo_copy).plan_vacuum_tool(spec)
    scene = SceneBuilder(repo_copy).build(C.VACUUM_VIEW, lambda b: C.select_vacuum(b, spec.name, "Tip_Test"),
                                          changeset=cs)
    selected = [m for m in scene.meshes if m.role != "context"]
    assert {m.path.name for m in selected if m.kind == "visual"} == {"Test_Holder.STL", "Test_Tip.STL"}
    assert {m.path.name for m in selected if m.kind == "collision"} == {"Test_Holder.STL",
                                                                         "Test_Tip_collision.STL"}


def test_tip_for_existing_tool(repo_copy, stl_factory):
    importer = ComponentImporter(repo_copy)
    tool = next(t for t in Catalog(repo_copy).vacuum_tools() if t.in_config and t.in_bringup)
    before = _lines(C.vacuum_config(repo_copy))
    importer.plan_vacuum_tip(tool.name, VacuumTipSpec("Tip_New", MeshSource(stl_factory("Tip_New.STL")))).apply()
    assert _only_added(before, _lines(C.vacuum_config(repo_copy)))
    refreshed = next(t for t in Catalog(repo_copy).vacuum_tools() if t.name == tool.name)
    tip = refreshed.child("Tip_New")
    assert tip is not None and tip.in_config and tip.in_bringup


@pytest.mark.parametrize("kind", ["1_jaw", "2_jaws"])
def test_new_jaws(repo_copy, stl_factory, kind):
    catalog = Catalog(repo_copy)
    gripper = next(g for g in catalog.grippers(kind) if g.in_config)
    spec = JawSpec(kind, gripper.name, "Jaw_Test",
                   MeshSource(stl_factory("Jaw_Test_1.STL")), MeshSource(stl_factory("Jaw_Test_2.STL")),
                   tcp=Offsets(z=-0.01), joint_offset_mm=2.0)
    ComponentImporter(repo_copy, catalog).plan_jaw(spec).apply()
    mesh_dir = catalog.jaw_mesh_dir(kind, gripper.name)
    assert (mesh_dir / "Jaw_Test_1.STL").is_file() and (mesh_dir / "Jaw_Test_2.STL").is_file()
    jaw = next(g for g in Catalog(repo_copy).grippers(kind) if g.name == gripper.name).child("Jaw_Test")
    assert jaw.in_config and jaw.in_bringup and not jaw.issues
    assert jaw.config["joint_offset_value"] == "2.0"
    scene = SceneBuilder(repo_copy).build(C.GRIPPERS[kind].view,
                                          lambda b: C.select_gripper(b, kind, gripper.name, "Jaw_Test"))
    assert scene.error is None
    assert {m.path.name for m in scene.meshes if m.role != "context"} == {"Jaw_Test_1.STL", "Jaw_Test_2.STL"}


@pytest.mark.parametrize("kind", list(C.CHUCKS))
def test_new_chuck(repo_copy, stl_factory, kind):
    spec_kind = C.CHUCKS[kind]
    if spec_kind.needs_smarpod and not repo_copy.has_smarpod:
        pytest.skip("smarpod model not available")
    before = _lines(spec_kind.config(repo_copy))
    spec = ChuckSpec(kind, "Chuck_Test", MeshSource(stl_factory("Chuck_Test.STL")), spawn=[(0.01, 0.0, 0.05)])
    ComponentImporter(repo_copy).plan_chuck(spec).apply()
    assert _only_added(before, _lines(spec_kind.config(repo_copy)))
    assert (spec_kind.mesh_dir(repo_copy) / "Chuck_Test.STL").is_file()
    item = next(c for c in Catalog(repo_copy).chucks(kind) if c.name == "Chuck_Test")
    assert item.in_bringup and not item.issues
    for prefix in spec_kind.spawn_prefixes:
        assert f"{prefix}_z" in item.config
    scene = SceneBuilder(repo_copy).build(spec_kind.view, lambda b: C.select_chuck(b, kind, "Chuck_Test"))
    assert scene.error is None, scene.error


def test_dispenser_tip_and_confocal(repo_copy, stl_factory):
    importer = ComponentImporter(repo_copy)
    importer.plan_dispenser_tip(DispenserTipSpec("Dis_Tip_Test", MeshSource(stl_factory("Dis_Tip_Test.STL")),
                                                 tcp_offset=0.0127)).apply()
    for kind in ("1K", "2K"):
        tip = next(t for t in Catalog(repo_copy).dispenser_tips(kind) if t.name == "Dis_Tip_Test")
        assert tip.in_bringup and tip.config[C.DISPENSERS[kind].offset_key] == "0.0127"
    importer.plan_confocal(ConfocalSpec("distance_sensor_test", MeshSource(stl_factory("ds_test.STL")),
                                        0.029, 0.016, 0.03)).apply()
    head = next(h for h in Catalog(repo_copy).confocal_heads() if h.name == "distance_sensor_test")
    assert head.in_bringup and head.config["z"] == "0.03"


def test_real_hw_bringup_is_updated(repo_copy, stl_factory, tmp_path):
    real = tmp_path / "real_bringup.yaml"
    shutil.copyfile(repo_copy.bringup_config, real)
    repo = RepoPaths.create(repo_copy.pm_robot, repo_copy.smarpod, real)
    cs = ComponentImporter(repo).plan_chuck(ChuckSpec("gonio_left", "Chuck_Real", MeshSource(stl_factory("C.STL"))))
    assert not cs.real_hw_bringup_missing
    cs.apply()
    data = yaml.safe_load(real.read_text(encoding="utf-8"))
    assert "Chuck_Real" in data["pm_robot_gonio_left"]["availabe_chucks"]


def test_validation_and_rollback(repo_copy, stl_factory):
    importer = ComponentImporter(repo_copy)
    existing = next(c for c in Catalog(repo_copy).chucks("gonio_left") if c.in_config)
    with pytest.raises(ImportValidationError):
        importer.plan_chuck(ChuckSpec("gonio_left", existing.name, MeshSource(stl_factory("A.STL"))))
    with pytest.raises(ImportValidationError):
        importer.plan_chuck(ChuckSpec("gonio_left", "bad name", MeshSource(stl_factory("B.STL"))))

    cs = importer.plan_chuck(ChuckSpec("gonio_left", "Chuck_Rollback", MeshSource(stl_factory("R.STL"))))
    bringup_before = repo_copy.bringup_config.read_bytes()

    def boom(_text):
        raise RuntimeError("simulated failure")
    cs.edits[-1].transform = boom
    with pytest.raises(ChangeSetError):
        cs.apply()
    assert repo_copy.bringup_config.read_bytes() == bringup_before
    assert not (C.CHUCKS["gonio_left"].mesh_dir(repo_copy) / "R.STL").exists()


def test_existing_mesh_with_other_content_is_rejected(repo_copy, stl_factory):
    target_dir = C.CHUCKS["gonio_left"].mesh_dir(repo_copy)
    target_dir.mkdir(parents=True, exist_ok=True)
    (target_dir / "Clash.STL").write_bytes(b"different")
    cs = ComponentImporter(repo_copy).plan_chuck(ChuckSpec("gonio_left", "Chuck_Clash",
                                                           MeshSource(stl_factory("Clash.STL"))))
    with pytest.raises(ChangeSetError):
        cs.apply()


def test_crlf_files_keep_line_endings(repo_copy, stl_factory):
    config = C.CHUCKS["gonio_left"].config(repo_copy)
    config.write_bytes(config.read_bytes().replace(b"\r\n", b"\n").replace(b"\n", b"\r\n"))
    ComponentImporter(repo_copy).plan_chuck(ChuckSpec("gonio_left", "Chuck_Crlf",
                                                      MeshSource(stl_factory("Crlf.STL")))).apply()
    data = config.read_bytes()
    assert data.count(b"\n") == data.count(b"\r\n")


def test_mm_mesh_is_scaled(repo_copy, stl_factory):
    import trimesh
    src = stl_factory("Big.STL", size=(10, 20, 30))  # "mm"
    cs = ComponentImporter(repo_copy).plan_chuck(ChuckSpec("gonio_left", "Chuck_Mm", MeshSource(src, scale=0.001)))
    cs.apply()
    mesh = trimesh.load(C.CHUCKS["gonio_left"].mesh_dir(repo_copy) / "Big.STL")
    assert max(mesh.extents) == pytest.approx(0.03)


def test_inertia_from_mesh_respects_minimum(stl_factory):
    inertial = from_mesh(stl_factory("Small.STL", size=(0.002, 0.002, 0.002)), mass=0.001, min_inertia=1e-5)
    assert inertial.ixx == pytest.approx(1e-5)
    big = from_mesh(stl_factory("Large.STL", size=(0.1, 0.1, 0.1)), mass=1.0, min_inertia=1e-9)
    assert big.ixx == pytest.approx(1.0 / 12 * (0.01 + 0.01))
