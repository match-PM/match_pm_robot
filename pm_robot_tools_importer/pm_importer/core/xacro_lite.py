"""A small, ROS-free evaluator for the subset of xacro used by the PM robot description.

It understands ``xacro:property``, ``xacro:if``/``xacro:unless``, ``xacro:include``,
``xacro:macro`` (with ``:=`` defaults and dynamic scoping like real xacro),
``xacro:arg``, ``${...}`` expressions, ``$(find pkg)``, ``$(arg name)``, ``$(env NAME)``
and ``xacro.load_yaml``.

YAML loading goes through a caller supplied hook, so the importer can feed in the
selected configuration, a zeroed calibration file, or not yet written config entries
(live preview of a new component).
"""

from __future__ import annotations

import math
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Callable

XACRO_NAMESPACES = ("http://ros.org/wiki/xacro", "https://ros.org/wiki/xacro",
                    "http://www.ros.org/wiki/xacro", "https://www.ros.org/wiki/xacro")


class XacroError(RuntimeError):
    pass


class _AttrDict(dict):
    """dict that also allows attribute access, like xacro's YamlDictWrapper."""

    def __getattr__(self, item):
        try:
            return self[item]
        except KeyError as exc:
            raise AttributeError(item) from exc


def wrap_yaml(data: Any) -> Any:
    if isinstance(data, ZeroCalibration):
        return data
    if isinstance(data, dict):
        return _AttrDict({k: wrap_yaml(v) for k, v in data.items()})
    if isinstance(data, list):
        return [wrap_yaml(v) for v in data]
    return data


class ZeroValue(float):
    """0.0 that can also be indexed: ``calib['Joint']['x_offset']`` -> 0.0."""

    def __new__(cls):
        return super().__new__(cls, 0.0)

    def __getitem__(self, key):
        return ZeroValue()

    def get(self, key, default=None):
        return default


class ZeroCalibration(dict):
    """Stands in for pm_robot_joint_calibration.yaml: every offset is zero."""

    def __getitem__(self, key):
        return ZeroValue()

    def __missing__(self, key):
        return ZeroValue()

    def get(self, key, default=None):
        return default


def _boolean(value: Any) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        low = value.strip().lower()
        if low in ("true", "1"):
            return True
        if low in ("false", "0", ""):
            return False
    raise XacroError(f"Cannot interpret {value!r} as boolean")


def eval_literal(value: Any) -> Any:
    """Mimics xacro's _eval_literal: numeric/boolean looking strings become numbers/bools."""
    if not isinstance(value, str):
        return value
    if len(value) >= 2 and value[0] == "'" and value[-1] == "'":
        return value[1:-1]
    if "_" in value:
        return value
    for conv in (int, float):
        try:
            return conv(value)
        except ValueError:
            pass
    if value.strip() in ("true", "True"):
        return True
    if value.strip() in ("false", "False"):
        return False
    return value


_SAFE_BUILTINS = {name: __builtins__[name] if isinstance(__builtins__, dict) else getattr(__builtins__, name)
                  for name in ("abs", "all", "any", "bool", "dict", "enumerate", "float", "int",
                               "isinstance", "len", "list", "max", "min", "range", "round", "sorted",
                               "str", "sum", "tuple", "zip")}
_MATH = {name: getattr(math, name) for name in ("pi", "sin", "cos", "tan", "asin", "acos", "atan",
                                                 "atan2", "sqrt", "radians", "degrees", "floor", "ceil")}


class _Scope:
    def __init__(self, parent: "_Scope | None" = None):
        self.parent = parent
        self.vars: dict[str, Any] = {}

    def flatten(self) -> dict[str, Any]:
        chain = []
        scope = self
        while scope is not None:
            chain.append(scope.vars)
            scope = scope.parent
        result: dict[str, Any] = {}
        for vars_ in reversed(chain):
            result.update(vars_)
        return result


class _Macro:
    def __init__(self, name: str, params: list[tuple[str, Any, bool]], body: ET.Element, base_dir: Path):
        self.name = name
        self.params = params  # (name, default, has_default)
        self.body = body
        self.base_dir = base_dir


class XacroLite:
    def __init__(self,
                 package_paths: dict[str, Path],
                 args: dict[str, str] | None = None,
                 yaml_loader: Callable[[Path], Any] | None = None,
                 env: dict[str, str] | None = None):
        self.package_paths = {k: Path(v) for k, v in package_paths.items()}
        self.args: dict[str, str] = dict(args or {})
        self.yaml_loader = yaml_loader or self._default_yaml_loader
        self.env = dict(os.environ)
        self.env.setdefault("HOME", str(Path.home()))
        if env:
            self.env.update(env)
        self.macros: dict[str, _Macro] = {}
        self.warnings: list[str] = []
        self._current_dir = Path.cwd()

    # ------------------------------------------------------------------ public
    def process_file(self, path: Path) -> ET.Element:
        out = ET.Element("robot")
        root = self._parse(Path(path))
        out.attrib.update({k: v for k, v in root.attrib.items() if not k.startswith("{")})
        self._process_children(root, out, _Scope(), Path(path).parent)
        return out

    # ----------------------------------------------------------------- helpers
    @staticmethod
    def _default_yaml_loader(path: Path) -> Any:
        import yaml
        with open(path, encoding="utf-8") as fh:
            return yaml.safe_load(fh)

    @staticmethod
    def _parse(path: Path) -> ET.Element:
        try:
            return ET.parse(path).getroot()
        except (ET.ParseError, OSError) as exc:
            raise XacroError(f"Cannot read {path}: {exc}") from exc

    @staticmethod
    def _xacro_tag(elem: ET.Element) -> str | None:
        tag = elem.tag
        if not isinstance(tag, str) or not tag.startswith("{"):
            return None
        ns, local = tag[1:].split("}", 1)
        return local if ns in XACRO_NAMESPACES else None

    def _load_yaml(self, filename) -> Any:
        path = Path(str(filename))
        if not path.is_absolute() and not str(filename).startswith("__"):
            path = self._current_dir / path
        return wrap_yaml(self.yaml_loader(path))

    def _xacro_module(self):
        load = self._load_yaml

        class _XacroModule:
            @staticmethod
            def load_yaml(filename):
                return load(filename)

            @staticmethod
            def message(*args, **kwargs):
                return ""

            warning = message
            error = message

        return _XacroModule

    # --------------------------------------------------------- substitution
    _SUBST_RE = re.compile(r"\$\(([^()]*)\)")

    def _substitute_args(self, text: str) -> str:
        def repl(match: re.Match) -> str:
            parts = match.group(1).split()
            if not parts:
                return match.group(0)
            cmd, rest = parts[0], parts[1:]
            if cmd == "find":
                pkg = rest[0]
                if pkg not in self.package_paths:
                    raise XacroError(f"Unknown package in $(find {pkg})")
                return self.package_paths[pkg].as_posix()
            if cmd == "arg":
                name = rest[0]
                if name not in self.args:
                    self.warnings.append(f"Undefined argument '{name}', using empty string")
                    self.args[name] = ""
                return str(self.args[name])
            if cmd == "env":
                return self.env.get(rest[0], "")
            if cmd == "optenv":
                return self.env.get(rest[0], " ".join(rest[1:]))
            if cmd == "eval":
                return str(self._eval_expr(" ".join(rest), _Scope()))
            return match.group(0)

        return self._SUBST_RE.sub(repl, text)

    def _eval_expr(self, expr: str, scope: _Scope) -> Any:
        namespace = dict(_MATH)
        namespace.update(scope.flatten())
        namespace["xacro"] = self._xacro_module()
        namespace["load_yaml"] = self._load_yaml
        namespace["True"] = True
        namespace["False"] = False
        try:
            return eval(expr, {"__builtins__": _SAFE_BUILTINS}, namespace)  # noqa: S307 - trusted repo files
        except Exception as exc:  # pragma: no cover - error path
            raise XacroError(f"Error evaluating '${{{expr}}}': {type(exc).__name__}: {exc}") from exc

    def _split_expressions(self, text: str) -> list[tuple[bool, str]]:
        """Split text into literal and ${...} expression parts (brace aware)."""
        parts: list[tuple[bool, str]] = []
        i = 0
        buf = ""
        while i < len(text):
            if text.startswith("$${", i):
                buf += "${"
                i += 3
                continue
            if text.startswith("${", i):
                depth = 1
                j = i + 2
                while j < len(text) and depth:
                    if text[j] == "{":
                        depth += 1
                    elif text[j] == "}":
                        depth -= 1
                    j += 1
                if depth:
                    raise XacroError(f"Unbalanced braces in '{text}'")
                if buf:
                    parts.append((False, buf))
                    buf = ""
                parts.append((True, text[i + 2:j - 1]))
                i = j
                continue
            buf += text[i]
            i += 1
        if buf:
            parts.append((False, buf))
        return parts

    def eval_text(self, text: str, scope: _Scope) -> Any:
        if text is None:
            return None
        text = self._substitute_args(text)
        if "${" not in text:
            return text
        parts = self._split_expressions(text)
        if len(parts) == 1 and parts[0][0]:
            return self._eval_expr(parts[0][1], scope)
        out = []
        for is_expr, chunk in parts:
            if is_expr:
                value = self._eval_expr(chunk, scope)
                out.append(str(value))
            else:
                out.append(chunk)
        return "".join(out)

    def _eval_attr(self, text: str, scope: _Scope) -> str:
        value = self.eval_text(text, scope)
        if isinstance(value, bool):
            return "true" if value else "false"
        return str(value)

    # ------------------------------------------------------------ processing
    def _process_children(self, src: ET.Element, dst: ET.Element, scope: _Scope, base_dir: Path) -> None:
        previous_dir, self._current_dir = self._current_dir, base_dir
        try:
            self._process_children_inner(src, dst, scope, base_dir)
        finally:
            self._current_dir = previous_dir

    def _process_children_inner(self, src: ET.Element, dst: ET.Element, scope: _Scope, base_dir: Path) -> None:
        for child in list(src):
            if not isinstance(child.tag, str):  # comments / processing instructions
                continue
            xtag = self._xacro_tag(child)
            if xtag is None:
                if child.tag.startswith("{"):
                    continue
                new = ET.SubElement(dst, child.tag)
                for key, val in child.attrib.items():
                    if key.startswith("{"):
                        continue
                    new.set(key, self._eval_attr(val, scope))
                if child.text and child.text.strip():
                    new.text = self._eval_attr(child.text.strip(), scope)
                self._process_children(child, new, scope, base_dir)
                continue
            self._process_xacro(xtag, child, dst, scope, base_dir)

    def _process_xacro(self, tag: str, elem: ET.Element, dst: ET.Element, scope: _Scope, base_dir: Path) -> None:
        if tag == "property":
            name = elem.get("name")
            if "value" in elem.attrib:
                value = eval_literal(self.eval_text(elem.get("value"), scope))
            elif "default" in elem.attrib:
                if name in scope.flatten():
                    return
                value = eval_literal(self.eval_text(elem.get("default"), scope))
            else:  # block property -> not used for geometry
                value = elem
            target = scope
            if elem.get("scope") == "parent" and scope.parent is not None:
                target = scope.parent
            elif elem.get("scope") == "global":
                while target.parent is not None:
                    target = target.parent
            target.vars[name] = value
        elif tag == "arg":
            name = elem.get("name")
            if name not in self.args:
                self.args[name] = str(self.eval_text(elem.get("default", ""), scope))
        elif tag in ("if", "unless"):
            cond = _boolean(eval_literal(self.eval_text(elem.get("value"), scope)))
            if cond == (tag == "if"):
                self._process_children(elem, dst, scope, base_dir)
        elif tag == "include":
            filename = str(self.eval_text(elem.get("filename"), scope))
            path = Path(filename)
            if not path.is_absolute():
                path = base_dir / path
            included = self._parse(path)
            self._process_children(included, dst, scope, path.parent)
        elif tag == "macro":
            self.macros[elem.get("name")] = _Macro(elem.get("name"), self._parse_params(elem.get("params", "")),
                                                   elem, base_dir)
        elif tag in self.macros:
            self._call_macro(self.macros[tag], elem, dst, scope)
        else:
            self.warnings.append(f"Unsupported xacro tag '{tag}' ignored")

    @staticmethod
    def _parse_params(params: str) -> list[tuple[str, Any, bool]]:
        result = []
        for token in re.findall(r"(?:[^\s']|'[^']*')+", params):
            if token.startswith("*"):
                continue
            if ":=" in token:
                name, default = token.split(":=", 1)
                if default.startswith("^|"):
                    default = default[2:]
                elif default == "^":
                    default = ""
                result.append((name, default, True))
            else:
                result.append((token, None, False))
        return result

    def _call_macro(self, macro: _Macro, call: ET.Element, dst: ET.Element, scope: _Scope) -> None:
        local = _Scope(scope)
        for name, default, has_default in macro.params:
            if name in call.attrib:
                local.vars[name] = eval_literal(self.eval_text(call.get(name), scope))
            elif has_default:
                local.vars[name] = eval_literal(self.eval_text(default, scope))
            else:
                raise XacroError(f"Macro '{macro.name}' called without parameter '{name}'")
        self._process_children(macro.body, dst, local, macro.base_dir)
