import numpy as np
import pytest

from pm_importer.core import components as C
from pm_importer.core.catalog import Catalog
from pm_importer.core.scene import SceneBuilder


def test_full_robot_evaluates(real_repo):
    model, _ = SceneBuilder(real_repo).build_model()
    assert model.has_link("Gripper_Rot_Plate")
    assert model.has_link("PM_Robot_Tool_TCP")
    missing = [v.mesh for link in model.links.values() for v in link.visuals if v.mesh and not v.mesh.is_file()]
    assert missing == []


def test_vacuum_tcp_follows_config(real_repo):
    builder = SceneBuilder(real_repo)
    tools = Catalog(real_repo).vacuum_tools()
    tool = next(t for t in tools if t.in_config and t.children)
    scene = builder.build(C.VACUUM_VIEW, lambda b: C.select_vacuum(b, tool.name, tool.children[0].name))
    assert scene.error is None
    tcp = next(f for f in scene.frames if f.name == "PM_Robot_Tool_TCP")
    expected_z = -0.04542 - float(tool.config["tool_TCP_z_offset"])
    assert tcp.transform[2, 3] == pytest.approx(expected_z)
    roles = {m.role for m in scene.meshes}
    assert {"highlight", "secondary", "context"} <= roles


@pytest.mark.parametrize("kind", ["1_jaw", "2_jaws"])
def test_gripper_jaws_render(real_repo, kind):
    catalog = Catalog(real_repo)
    gripper = next(g for g in catalog.grippers(kind) if g.in_config and g.children)
    jaw = next(j for j in gripper.children if j.in_config)
    scene = SceneBuilder(real_repo).build(C.GRIPPERS[kind].view,
                                          lambda b: C.select_gripper(b, kind, gripper.name, jaw.name))
    assert scene.error is None
    assert any(m.role == "highlight" for m in scene.meshes)
    assert any(m.role == "secondary" for m in scene.meshes)


@pytest.mark.parametrize("kind", list(C.CHUCKS))
def test_chucks_render(real_repo, kind):
    spec = C.CHUCKS[kind]
    if spec.needs_smarpod and not real_repo.has_smarpod:
        pytest.skip("smarpod model not available")
    chuck = next(c for c in Catalog(real_repo).chucks(kind) if c.in_config and c.name != "empty")
    scene = SceneBuilder(real_repo).build(spec.view, lambda b: C.select_chuck(b, kind, chuck.name))
    assert scene.error is None, scene.error
    assert any(m.role == "highlight" for m in scene.meshes)


def test_smarpod_view_only_shows_hexapod(real_repo):
    if not real_repo.has_smarpod:
        pytest.skip("smarpod model not available")
    scene = SceneBuilder(real_repo).build(C.CHUCKS["smarpod"].view,
                                          lambda b: C.select_chuck(b, "smarpod", "chuck_fiber"))
    assert not any("Smarpod_Station.STL" in m.path.name for m in scene.meshes)


def test_confocal_and_dispenser_render(real_repo):
    builder = SceneBuilder(real_repo)
    head = Catalog(real_repo).confocal_heads()[0]
    scene = builder.build(C.CONFOCAL_VIEW, lambda b: C.select_confocal(b, head.name))
    assert scene.error is None
    assert any(m.role == "highlight" for m in scene.meshes)
    tip = next(t for t in Catalog(real_repo).dispenser_tips("1K") if t.name != "empty")
    scene = builder.build(C.DISPENSERS["1K"].view, lambda b: C.select_dispenser_tip(b, "1K", tip.name))
    assert scene.error is None
    tcp = next(f for f in scene.frames if f.name == "1K_Dispenser_TCP")
    assert np.all(np.isfinite(tcp.transform))
