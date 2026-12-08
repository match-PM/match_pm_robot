"""YAML editing that keeps the hand written config files byte-identical outside of the change.

* Component config files (``urdf_configs/*.yaml``, smarpod chuck configs) are edited by
  inserting a rendered text block. The result is parsed again and compared with the
  original data, so the only structural difference must be the new entry.
* Bringup files are machine written; they round-trip losslessly through ruamel.yaml.
"""

from __future__ import annotations

import copy
import io
import re
from typing import Any, Callable

import yaml
from ruamel.yaml import YAML


class YamlEditError(RuntimeError):
    pass


# ------------------------------------------------------------------ formatting
def fmt_num(value: float) -> str:
    value = float(value)
    if value == 0:
        return "0.0"
    text = f"{value:.10g}"
    if "e" not in text and "." not in text:
        text += ".0"
    return text


def _scalar(value: Any) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, float)):
        return f'"{fmt_num(value)}"'
    text = str(value).replace("\\", "\\\\").replace('"', '\\"')
    return f'"{text}"'


def render_mapping(mapping: dict[str, Any], indent: int) -> list[str]:
    """Render a mapping in the style of the urdf config files (all scalars double quoted)."""
    pad = " " * indent
    lines: list[str] = []
    for key, value in mapping.items():
        if isinstance(value, dict):
            lines.append(f"{pad}{key}:")
            lines.extend(render_mapping(value, indent + 2))
        else:
            lines.append(f"{pad}{key}: {_scalar(value)}")
    return lines


def render_entry(key: str, mapping: dict[str, Any], indent: int = 0) -> str:
    return "\n".join([" " * indent + f"{key}:"] + render_mapping(mapping, indent + 2)) + "\n"


def plain(mapping: dict[str, Any]) -> dict[str, Any]:
    """What PyYAML returns for a rendered mapping (all scalars are strings)."""
    out = {}
    for key, value in mapping.items():
        if isinstance(value, dict):
            out[key] = plain(value)
        elif isinstance(value, bool):
            out[key] = value
        elif isinstance(value, (int, float)):
            out[key] = fmt_num(value)
        else:
            out[key] = str(value)
    return out


# --------------------------------------------------------------- text inserts
_TOP_KEY_RE = re.compile(r"^([^\s#][^:]*?)\s*:(\s|$)")


def _load(text: str) -> Any:
    try:
        return yaml.safe_load(text) or {}
    except yaml.YAMLError as exc:
        raise YamlEditError(f"YAML parse error: {exc}") from exc


def insert_top_level(text: str, key: str, mapping: dict[str, Any]) -> str:
    """Append ``key: mapping`` as a new top-level entry."""
    before = _load(text)
    if key in before:
        raise YamlEditError(f"Entry '{key}' already exists")
    new_text = text
    if new_text and not new_text.endswith("\n"):
        new_text += "\n"
    if new_text.strip() and not new_text.endswith("\n\n"):
        new_text += "\n"  # blank line between entries, like the existing files
    new_text += render_entry(key, mapping)
    _verify(before, new_text, [key], plain(mapping))
    return new_text


def insert_nested(text: str, parent_key: str, key: str, mapping: dict[str, Any]) -> str:
    """Insert ``key: mapping`` as the last child of the top-level entry ``parent_key``."""
    before = _load(text)
    if parent_key not in before or not isinstance(before[parent_key], dict):
        raise YamlEditError(f"Entry '{parent_key}' not found")
    if key in before[parent_key]:
        raise YamlEditError(f"Entry '{parent_key}/{key}' already exists")

    lines = text.splitlines()
    start = None
    for idx, line in enumerate(lines):
        match = _TOP_KEY_RE.match(line)
        if match and match.group(1).strip().strip("'\"") == parent_key:
            start = idx
            break
    if start is None:
        raise YamlEditError(f"Could not locate '{parent_key}' in the file text")
    end = len(lines)
    for idx in range(start + 1, len(lines)):
        if _TOP_KEY_RE.match(lines[idx]):
            end = idx
            break
    last = start
    for idx in range(start + 1, end):
        stripped = lines[idx].strip()
        if stripped and not stripped.startswith("#"):
            last = idx
    block = render_entry(key, mapping, indent=2).rstrip("\n").split("\n")
    new_lines = lines[:last + 1] + block + lines[last + 1:]
    new_text = "\n".join(new_lines) + "\n"
    _verify(before, new_text, [parent_key, key], plain(mapping))
    return new_text


def _verify(before: dict, new_text: str, path: list[str], expected: Any) -> None:
    after = _load(new_text)
    target = after
    for part in path:
        if not isinstance(target, dict) or part not in target:
            raise YamlEditError(f"Verification failed: '{'/'.join(path)}' missing after edit")
        target = target[part]
    if target != expected:
        raise YamlEditError(f"Verification failed: '{'/'.join(path)}' does not match the intended entry")
    stripped = copy.deepcopy(after)
    holder = stripped
    for part in path[:-1]:
        holder = holder[part]
    del holder[path[-1]]
    if stripped != before:
        raise YamlEditError("Verification failed: the edit changed other entries of the file")


# ------------------------------------------------------ text rename / replace
_KEY_LINE_RE = re.compile(r"""^(\s*)(?:'([^']*)'|"([^"]*)"|([^\s:#'"][^:]*?))(\s*:)(.*)$""")


def _key_of(line: str) -> str | None:
    match = _KEY_LINE_RE.match(line)
    if not match:
        return None
    return next(g for g in (match.group(2), match.group(3), match.group(4)) if g is not None).strip()


def _indent(line: str) -> int:
    return len(line) - len(line.lstrip(" "))


def _content(line: str) -> bool:
    stripped = line.strip()
    return bool(stripped) and not stripped.startswith("#")


def _locate(lines: list[str], path: list[str]) -> int:
    """Index of the line holding the key at ``path`` (mapping keys only, any depth)."""
    start, end, found = 0, len(lines), -1
    for key in path:
        child_indent, found = None, -1
        for idx in range(start, end):
            if not _content(lines[idx]):
                continue
            indent = _indent(lines[idx])
            if child_indent is None:
                child_indent = indent
            if indent == child_indent and _key_of(lines[idx]) == key:
                if found >= 0:
                    raise YamlEditError(f"Key '{key}' occurs twice")
                found = idx
        if found < 0:
            raise YamlEditError(f"Key '{'/'.join(path)}' not found in the file text")
        block_end = end
        for idx in range(found + 1, end):
            if _content(lines[idx]) and _indent(lines[idx]) <= child_indent:
                block_end = idx
                break
        start, end = found + 1, block_end
    return found


def _split_lines(text: str) -> tuple[list[str], str]:
    return text.splitlines(), ("\n" if text.endswith("\n") else "")


def rename_key(text: str, path: list[str], new_key: str) -> str:
    """Rename the mapping key at ``path``; everything else stays byte-identical."""
    before = _load(text)
    parent = get_path(before, path[:-1]) if len(path) > 1 else before
    if not isinstance(parent, dict) or path[-1] not in parent:
        raise YamlEditError(f"Entry '{'/'.join(path)}' not found")
    if new_key in parent:
        raise YamlEditError(f"Entry '{'/'.join(path[:-1] + [new_key])}' already exists")
    lines, tail = _split_lines(text)
    idx = _locate(lines, path)
    match = _KEY_LINE_RE.match(lines[idx])
    lines[idx] = f"{match.group(1)}{new_key}{match.group(5)}{match.group(6)}"
    new_text = "\n".join(lines) + tail

    expected = copy.deepcopy(before)
    holder = expected if len(path) == 1 else get_path(expected, path[:-1])
    holder[new_key] = holder.pop(path[-1])
    if _load(new_text) != expected:
        raise YamlEditError("Verification failed: renaming changed other entries")
    return new_text


def set_scalar(text: str, path: list[str], value: str) -> str:
    """Replace the (string) value at ``path``, keeping key spacing and a trailing comment."""
    before = _load(text)
    get_path(before, path)
    lines, tail = _split_lines(text)
    idx = _locate(lines, path)
    match = _KEY_LINE_RE.match(lines[idx])
    rest = match.group(6)
    comment = re.search(r"\s+#[^\"']*$", rest)
    prefix = lines[idx][:len(lines[idx]) - len(rest)]
    lines[idx] = f'{prefix} "{value}"' + (comment.group(0) if comment else "")
    new_text = "\n".join(lines) + tail

    expected = copy.deepcopy(before)
    holder = expected if len(path) == 1 else get_path(expected, path[:-1])
    holder[path[-1]] = value
    if _load(new_text) != expected:
        raise YamlEditError("Verification failed: replacing the value changed other entries")
    return new_text


# ---------------------------------------------------------- ruamel round trip
def _ruamel() -> YAML:
    y = YAML()
    y.preserve_quotes = True
    y.width = 4096
    y.indent(mapping=2, sequence=2, offset=0)
    return y


def roundtrip_edit(text: str, mutate: Callable[[Any], None]) -> str:
    """Load with ruamel, apply ``mutate`` and dump again (lossless for the bringup files)."""
    y = _ruamel()
    data = y.load(text)
    mutate(data)
    buf = io.StringIO()
    y.dump(data, buf)
    return buf.getvalue()


def get_path(data: Any, path: list[str]) -> Any:
    node = data
    for part in path:
        if not isinstance(node, dict) or part not in node:
            raise YamlEditError(f"Key '{'/'.join(path)}' not found")
        node = node[part]
    return node
