import pytest

from pm_importer.core.yaml_io import YamlEditError, insert_nested, insert_top_level, roundtrip_edit

TRAILING = "    "  # trailing spaces as in the real config files
SOURCE = """\
Tool_A:
  tool_TCP_z_offset: "0.036"
  inertia_ixx: "2.1E-05\"""" + TRAILING + """
  Tip_1:
    mass: "0.001"
    calibration_file_name : "CF_Tip_1.json"


Tool_B:
  tool_TCP_z_offset: "0.029"
"""


def test_insert_top_level_keeps_existing_text():
    new = insert_top_level(SOURCE, "Tool_C", {"tool_TCP_z_offset": 0.04, "color": "grey"})
    assert new.startswith(SOURCE.rstrip())
    assert 'Tool_C:\n  tool_TCP_z_offset: "0.04"\n  color: "grey"\n' in new


def test_insert_nested_only_adds_lines():
    new = insert_nested(SOURCE, "Tool_A", "Tip_2", {"mass": 0.002})
    old_lines = SOURCE.splitlines()
    new_lines = new.splitlines()
    added = [line for line in new_lines if line not in old_lines]
    assert added == ["  Tip_2:", '    mass: "0.002"']
    # untouched odd formatting is preserved
    assert '  inertia_ixx: "2.1E-05"' + TRAILING in new_lines
    assert '    calibration_file_name : "CF_Tip_1.json"' in new_lines
    # inserted before the blank lines separating Tool_B
    assert new_lines.index("  Tip_2:") < new_lines.index("Tool_B:")


def test_duplicates_are_rejected():
    with pytest.raises(YamlEditError):
        insert_top_level(SOURCE, "Tool_A", {"x": 1})
    with pytest.raises(YamlEditError):
        insert_nested(SOURCE, "Tool_A", "Tip_1", {"x": 1})
    with pytest.raises(YamlEditError):
        insert_nested(SOURCE, "Tool_X", "Tip_1", {"x": 1})


def test_roundtrip_edit_appends_to_list():
    text = "section:\n  availabe_chucks:\n  - a\n  - b\n  use_chuck: a\n"
    new = roundtrip_edit(text, lambda d: d["section"]["availabe_chucks"].append("c"))
    assert new == "section:\n  availabe_chucks:\n  - a\n  - b\n  - c\n  use_chuck: a\n"
