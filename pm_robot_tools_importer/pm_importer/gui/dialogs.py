"""Dialogs: add components (with live 3D preview), confirm a ChangeSet, settings."""

from __future__ import annotations

import html
from typing import Callable

from qtpy import QtCore, QtWidgets

from ..core import components as C
from ..core.catalog import Catalog
from ..core.changeset import ChangeSet, ChangeSetError
from ..core.importer import (ChuckSpec, ComponentImporter, ConfocalSpec, DispenserTipSpec, ImportValidationError,
                             JawSpec, VacuumTipSpec, VacuumToolSpec, suggested_confocal_name)
from ..core.renamer import ComponentRenamer, RenameTarget
from ..core.repo import RepoError, RepoPaths
from ..core.scene import SceneBuilder
from ..core.settings import Settings
from .viewer import Viewer
from .widgets import InertiaEditor, NameEdit, OffsetsEditor, StlPicker, color_combo, mm_spin

Plan = tuple[ChangeSet, C.ViewSpec, Callable[[dict], None]]


# ----------------------------------------------------------------- confirm
def _html_warning(text: str) -> str:
    return "&#9888; " + html.escape(text).replace(chr(10), "<br>&nbsp;&nbsp;&nbsp;")


def confirm_changeset(parent: QtWidgets.QWidget, cs: ChangeSet, action: str = "Import") -> bool:
    dialog = QtWidgets.QDialog(parent)
    dialog.setWindowTitle(f"Confirm {action.lower()}")
    dialog.resize(900, 480)
    layout = QtWidgets.QVBoxLayout(dialog)
    layout.addWidget(QtWidgets.QLabel(f"<b>{cs.title}</b><br>The following changes will be made:"))
    text = QtWidgets.QPlainTextEdit("\n".join(cs.describe()))
    text.setReadOnly(True)
    text.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.NoWrap)
    layout.addWidget(text, 1)
    if cs.warnings:
        warn = QtWidgets.QLabel("<br>".join(_html_warning(w) for w in cs.warnings))
        warn.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        warn.setWordWrap(True)
        warn.setStyleSheet("color:#b35900")
        layout.addWidget(warn)
    buttons = QtWidgets.QDialogButtonBox()
    label = f"{action} without real-HW bringup" if cs.real_hw_bringup_missing else action
    ok = buttons.addButton(label, QtWidgets.QDialogButtonBox.ButtonRole.AcceptRole)
    buttons.addButton(QtWidgets.QDialogButtonBox.StandardButton.Cancel)
    if cs.real_hw_bringup_missing:
        ok.setStyleSheet("color:#b35900; font-weight:bold")
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addWidget(buttons)
    return dialog.exec() == QtWidgets.QDialog.DialogCode.Accepted


def apply_changeset(parent: QtWidgets.QWidget, cs: ChangeSet, action: str = "Import") -> bool:
    if not confirm_changeset(parent, cs, action):
        return False
    try:
        warnings = cs.apply()
    except ChangeSetError as exc:
        QtWidgets.QMessageBox.critical(parent, f"{action} failed", str(exc))
        return False
    lines = [f"<b>{cs.title}</b>: done."]
    lines += [_html_warning(w) for w in warnings]
    lines += [f"&#8505; {n}" for n in cs.notes]
    lines.append("Review the changes with git and commit them.")
    QtWidgets.QMessageBox.information(parent, f"{action} finished", "<br><br>".join(lines))
    return True


# --------------------------------------------------------------- base class
class AddDialog(QtWidgets.QDialog):
    """Form on the left, live preview on the right. Subclasses implement ``plan``."""

    hint = ""

    def __init__(self, repo: RepoPaths, catalog: Catalog, title: str, parent=None):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.resize(1400, 850)
        self.repo = repo
        self.catalog = catalog
        self.importer = ComponentImporter(repo, catalog)
        self.builder = SceneBuilder(repo)
        self.created: str | None = None
        self._first_preview = True

        form_widget = QtWidgets.QWidget()
        self.form = QtWidgets.QFormLayout(form_widget)
        self.form.setFieldGrowthPolicy(QtWidgets.QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        if self.hint:
            hint = QtWidgets.QLabel(self.hint)
            hint.setWordWrap(True)
            hint.setStyleSheet("background:#eef4fb; padding:6px; border-radius:4px")
            self.form.addRow(hint)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(form_widget)
        scroll.setMinimumWidth(480)

        self.viewer = Viewer()
        splitter = QtWidgets.QSplitter()
        splitter.addWidget(scroll)
        splitter.addWidget(self.viewer)
        splitter.setStretchFactor(1, 1)

        self.messages = QtWidgets.QLabel()
        self.messages.setWordWrap(True)
        self.buttons = QtWidgets.QDialogButtonBox()
        self.import_button = self.buttons.addButton("Import…", QtWidgets.QDialogButtonBox.ButtonRole.AcceptRole)
        self.buttons.addButton(QtWidgets.QDialogButtonBox.StandardButton.Cancel)
        self.buttons.accepted.connect(self._import)
        self.buttons.rejected.connect(self.reject)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(splitter, 1)
        layout.addWidget(self.messages)
        layout.addWidget(self.buttons)

        self._timer = QtCore.QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(350)
        self._timer.timeout.connect(self.refresh_preview)

    # ------------------------------------------------------------- helpers
    def watch(self, *widgets) -> None:
        for widget in widgets:
            for name in ("changed", "textChanged", "valueChanged", "toggled", "currentIndexChanged"):
                signal = getattr(widget, name, None)
                if signal is not None and hasattr(signal, "connect"):
                    signal.connect(lambda *_: self._timer.start())
                    break

    def showEvent(self, event):  # noqa: N802 - Qt API
        super().showEvent(event)
        self._timer.start()

    def done(self, result):  # noqa: D401 - Qt API
        self.viewer.close_viewer()
        super().done(result)

    # ------------------------------------------------------------ to override
    def plan(self) -> Plan:
        raise NotImplementedError

    def created_name(self) -> str:
        return ""

    # ------------------------------------------------------------- actions
    def refresh_preview(self) -> None:
        try:
            cs, view, select = self.plan()
        except (ImportValidationError, ValueError, KeyError, OSError) as exc:
            self.messages.setText(f"<span style='color:#c00'>{exc}</span>")
            self.import_button.setEnabled(False)
            return
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.CursorShape.WaitCursor)
        try:
            scene = self.builder.build(view, select, cs)
            self.viewer.set_scene(scene, reset_camera=self._first_preview)
            self._first_preview = False
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        notes = [f"&#9888; {w}" for w in cs.warnings]
        self.messages.setText("<span style='color:#b35900'>" + "<br>".join(notes) + "</span>")
        self.import_button.setEnabled(scene.error is None)

    def _import(self) -> None:
        try:
            cs, _, _ = self.plan()
        except (ImportValidationError, ValueError, KeyError, OSError) as exc:
            QtWidgets.QMessageBox.warning(self, "Cannot import", str(exc))
            return
        if apply_changeset(self, cs):
            self.created = self.created_name()
            self.accept()

    # ---------------------------------------------------------- candidates
    def tool_candidates(self) -> list[tuple[str, dict]]:
        return [(t.name, t.config) for t in self.catalog.vacuum_tools() if t.config]

    def tip_candidates(self) -> list[tuple[str, dict]]:
        return [(f"{t.name} / {tip.name}", tip.config) for t in self.catalog.vacuum_tools()
                for tip in t.children if tip.config]

    def jaw_candidates(self, kind: str) -> list[tuple[str, dict]]:
        out = []
        for gripper in self.catalog.grippers(kind):
            for jaw in gripper.children:
                for sub in ("Jaw_1", "Jaw_2"):
                    if jaw.config and isinstance(jaw.config.get(sub), dict):
                        out.append((f"{gripper.name} / {jaw.name} / {sub}", jaw.config[sub]))
        return out

    def chuck_candidates(self, kind: str) -> list[tuple[str, dict]]:
        return [(c.name, c.config) for c in self.catalog.chucks(kind)
                if c.config and "mass" in c.config]


class _AutoName(QtCore.QObject):
    """Keeps a derived line edit in sync with a source until the user edits it."""

    def __init__(self, source: QtWidgets.QLineEdit, target: QtWidgets.QLineEdit, fmt: Callable[[str], str]):
        super().__init__(target)  # parented to the target so it lives as long as the dialog
        self._auto = True
        self._target = target
        self._fmt = fmt
        source.textChanged.connect(self._sync)
        target.textEdited.connect(self._edited)

    def _sync(self, text: str) -> None:
        if self._auto:
            self._target.setText(self._fmt(text) if text else "")

    def _edited(self, _text: str) -> None:
        self._auto = False


# ------------------------------------------------------------ vacuum tools
class AddVacuumToolDialog(AddDialog):
    hint = ("A vacuum tool consists of a holder and a tip. <b>Both STLs must be exported with their origin at "
            "the tool TCP</b> (the tip end) and axes parallel to the tool changer. The TCP offset defines how far "
            "the TCP lies below the tool changer flange. Check in the preview that the holder touches the tool "
            "changer and that the frame <i>PM_Robot_Tool_TCP</i> sits at the tip.")

    def __init__(self, repo, catalog, parent=None):
        super().__init__(repo, catalog, "Add vacuum tool", parent)
        self.name = NameEdit("e.g. Siemens_Vacuum_Array_long")
        self.folder = QtWidgets.QLineEdit()
        _AutoName(self.name, self.folder, lambda t: t)
        self.holder = StlPicker()
        self.tcp = OffsetsEditor()
        self.tcp.spins["z"].setValue(25.0)
        self.holder_color = color_combo("grey")
        self.holder_inertia = InertiaEditor("Holder inertia", self.tool_candidates(), self.holder)

        self.tip_name = NameEdit("e.g. Tip_Vacuum_Array_long")
        self.tip = StlPicker()
        self.tip_color = color_combo("white")
        self.tip_inertia = InertiaEditor("Tip inertia", self.tip_candidates(), self.tip)
        self.calibration = QtWidgets.QLineEdit()
        _AutoName(self.tip_name, self.calibration, lambda t: f"CF_{t}.json")

        f = self.form
        f.addRow(QtWidgets.QLabel("<b>Tool holder</b>"))
        f.addRow("Tool name", self.name)
        f.addRow("Mesh folder", self.folder)
        f.addRow("Holder STL", self.holder)
        f.addRow("TCP offset", self.tcp)
        f.addRow("Color", self.holder_color)
        f.addRow(self.holder_inertia)
        f.addRow(QtWidgets.QLabel("<b>Tip</b>"))
        f.addRow("Tip name", self.tip_name)
        f.addRow("Tip STL", self.tip)
        f.addRow("Color", self.tip_color)
        f.addRow("Calibration file", self.calibration)
        f.addRow(self.tip_inertia)
        self.watch(self.name, self.folder, self.holder, self.tcp, self.holder_inertia, self.tip_name, self.tip,
                   self.tip_inertia, self.holder_color, self.tip_color)

    def plan(self) -> Plan:
        tip = VacuumTipSpec(self.tip_name.text(), self.tip.source(), self.tip_inertia.inertial(),
                            self.tip_color.currentText(), self.calibration.text().strip() or None)
        spec = VacuumToolSpec(self.name.text(), self.holder.source(), self.tcp.offsets(), tip,
                              self.holder_inertia.inertial(), self.folder.text().strip() or None,
                              self.holder_color.currentText())
        cs = self.importer.plan_vacuum_tool(spec)
        return cs, C.VACUUM_VIEW, lambda b: C.select_vacuum(b, spec.name, tip.name)

    def created_name(self) -> str:
        return self.name.text()


class AddVacuumTipDialog(AddDialog):
    hint = ("The tip STL must be exported with its origin at the tool TCP, in the same frame as the holder "
            "(see frame <i>PM_Robot_Tool_TCP</i>).")

    def __init__(self, repo, catalog, tool: str, parent=None):
        super().__init__(repo, catalog, f"Add tip to vacuum tool '{tool}'", parent)
        self.tool = tool
        self.name = NameEdit("e.g. Tip_R_A800_I400")
        self.tip = StlPicker()
        self.color = color_combo("white")
        self.inertia = InertiaEditor("Tip inertia", self.tip_candidates(), self.tip)
        self.calibration = QtWidgets.QLineEdit()
        _AutoName(self.name, self.calibration, lambda t: f"CF_{t}.json")
        self.form.addRow("Tool", QtWidgets.QLabel(tool))
        self.form.addRow("Tip name", self.name)
        self.form.addRow("Tip STL", self.tip)
        self.form.addRow("Color", self.color)
        self.form.addRow("Calibration file", self.calibration)
        self.form.addRow(self.inertia)
        self.watch(self.name, self.tip, self.inertia, self.color)

    def plan(self) -> Plan:
        tip = VacuumTipSpec(self.name.text(), self.tip.source(), self.inertia.inertial(), self.color.currentText(),
                            self.calibration.text().strip() or None)
        cs = self.importer.plan_vacuum_tip(self.tool, tip)
        return cs, C.VACUUM_VIEW, lambda b: C.select_vacuum(b, self.tool, tip.name)

    def created_name(self) -> str:
        return self.name.text()


# --------------------------------------------------------------------- jaws
class AddJawDialog(AddDialog):
    hint = ("Both jaw STLs must be exported in the same frame as the existing jaws of this gripper, i.e. relative "
            "to the frames <i>Tool_Parallel_Gripper_Jaw_1_Point</i> / <i>_Jaw_2_Point</i> shown in the preview. "
            "The TCP offset moves <i>PM_Robot_Tool_TCP</i> to the gripping point.")

    def __init__(self, repo, catalog, kind: str, tool: str, parent=None):
        super().__init__(repo, catalog, f"Add jaws to {C.GRIPPERS[kind].label.lower()} '{tool}'", parent)
        self.kind, self.tool = kind, tool
        self.name = NameEdit("e.g. Jaw_Flat_2mm")
        self.jaw_1 = StlPicker()
        self.jaw_2 = StlPicker()
        self.tcp = OffsetsEditor()
        self.joint_offset = mm_spin(0.0, -100.0, 100.0)
        self.joint_offset.setToolTip("joint_offset_value of the gripper joint (mm)")
        candidates = self.jaw_candidates(kind)
        self.inertia_1 = InertiaEditor("Jaw 1 inertia", candidates, self.jaw_1)
        self.inertia_2 = InertiaEditor("Jaw 2 inertia", candidates, self.jaw_2)
        self.calibration = QtWidgets.QLineEdit()
        _AutoName(self.name, self.calibration, lambda t: f"CF_{t}.json")
        try:
            folder = catalog.jaw_mesh_dir(kind, tool)
            folder_text = str(folder.relative_to(repo.pm_robot))
        except (ValueError, OSError) as exc:
            folder_text = f"<span style='color:#c00'>{exc}</span>"
        f = self.form
        f.addRow("Gripper", QtWidgets.QLabel(f"{tool}  (meshes go to {folder_text})"))
        f.addRow("Jaw name", self.name)
        f.addRow("Jaw 1 STL", self.jaw_1)
        f.addRow("Jaw 2 STL", self.jaw_2)
        f.addRow("TCP offset", self.tcp)
        f.addRow("Joint offset", self.joint_offset)
        f.addRow("Calibration file", self.calibration)
        f.addRow(self.inertia_1)
        f.addRow(self.inertia_2)
        self.watch(self.name, self.jaw_1, self.jaw_2, self.tcp, self.joint_offset, self.inertia_1, self.inertia_2)

    def plan(self) -> Plan:
        spec = JawSpec(self.kind, self.tool, self.name.text(), self.jaw_1.source(), self.jaw_2.source(),
                       self.tcp.offsets(), self.joint_offset.value(), self.inertia_1.inertial(),
                       self.inertia_2.inertial(), self.calibration.text().strip() or None)
        cs = self.importer.plan_jaw(spec)
        return cs, C.GRIPPERS[self.kind].view, lambda b: C.select_gripper(b, self.kind, self.tool, spec.name)

    def created_name(self) -> str:
        return self.name.text()


# ------------------------------------------------------------------- chucks
class AddChuckDialog(AddDialog):
    def __init__(self, repo, catalog, kind: str, parent=None):
        spec = C.CHUCKS[kind]
        self.hint = (f"The chuck STL must be exported in the same frame as the existing {spec.label.lower()}s "
                     "(origin = chuck mounting frame shown in the preview). The spawn offsets define where parts "
                     "are placed on the chuck; they are drawn as frames in the preview.")
        super().__init__(repo, catalog, f"Add {spec.label.lower()}", parent)
        self.kind = kind
        self.name = NameEdit("e.g. Chuck_Carrier_V3")
        self.stl = StlPicker()
        self.color = color_combo("white")
        self.inertia = InertiaEditor("Chuck inertia", self.chuck_candidates(kind), self.stl)
        self.spawns = [OffsetsEditor(rotations=False) for _ in spec.spawn_prefixes]
        self.form.addRow("Chuck name", self.name)
        self.form.addRow("Chuck STL", self.stl)
        for prefix, editor in zip(spec.spawn_prefixes, self.spawns):
            self.form.addRow(prefix.replace("_", " "), editor)
        self.form.addRow("Color", self.color)
        self.form.addRow(self.inertia)
        self.watch(self.name, self.stl, self.color, self.inertia, *self.spawns)

    def plan(self) -> Plan:
        spec = ChuckSpec(self.kind, self.name.text(), self.stl.source(), [s.xyz_m() for s in self.spawns],
                         self.inertia.inertial(), self.color.currentText())
        cs = self.importer.plan_chuck(spec)
        return cs, C.CHUCKS[self.kind].view, lambda b: C.select_chuck(b, self.kind, spec.name)

    def created_name(self) -> str:
        return self.name.text()


# --------------------------------------------------------- dispenser tips
class AddDispenserTipDialog(AddDialog):
    hint = ("The needle STL must be exported with its origin at the needle mount, like the existing tips. "
            "The TCP offset is the distance from the mount to the needle tip (frame <i>…_Dispenser_TCP</i>).")

    def __init__(self, repo, catalog, parent=None):
        super().__init__(repo, catalog, "Add dispense needle", parent)
        self.name = NameEdit("e.g. Dis_Tip_Green_I_200_A400_L12700")
        self.stl = StlPicker()
        self.offset = mm_spin(12.7, 0.0, 200.0)
        self.use_1k = QtWidgets.QCheckBox("1K dispenser")
        self.use_1k.setChecked(True)
        self.use_2k = QtWidgets.QCheckBox("2K dispenser")
        self.use_2k.setChecked(True)
        self.color = color_combo("orange")
        candidates = [(t.name, t.config) for t in catalog.dispenser_tips("1K") if t.config and t.name != "empty"]
        self.inertia = InertiaEditor("Needle inertia", candidates, self.stl)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.use_1k)
        row.addWidget(self.use_2k)
        self.form.addRow("Tip name", self.name)
        self.form.addRow("Needle STL", self.stl)
        self.form.addRow("TCP offset", self.offset)
        self.form.addRow("Add to", row)
        self.form.addRow("Color", self.color)
        self.form.addRow(self.inertia)
        self.watch(self.name, self.stl, self.offset, self.use_1k, self.use_2k, self.color, self.inertia)

    def plan(self) -> Plan:
        dispensers = tuple(k for k, box in (("1K", self.use_1k), ("2K", self.use_2k)) if box.isChecked())
        spec = DispenserTipSpec(self.name.text(), self.stl.source(), self.offset.value() / 1000, dispensers,
                                self.inertia.inertial(), self.color.currentText())
        cs = self.importer.plan_dispenser_tip(spec)
        kind = dispensers[0]
        return cs, C.DISPENSERS[kind].view, lambda b: C.select_dispenser_tip(b, kind, spec.name)

    def created_name(self) -> str:
        return self.name.text()


# ----------------------------------------------------------------- confocal
class AddConfocalDialog(AddDialog):
    hint = ("A confocal sensor head variant: the STL is placed at the sensor TCP "
            "(<i>TCP_Confocal_Sensor_Top</i>), the offsets define the TCP relative to the camera/tool head. "
            "A simplified collision STL is recommended.")

    def __init__(self, repo, catalog, parent=None):
        super().__init__(repo, catalog, "Add confocal sensor head config", parent)
        self.offsets = OffsetsEditor(rotations=False)
        for key, value in (("x", 29.0), ("y", 16.0), ("z", 5.0)):
            self.offsets.spins[key].setValue(value)
        self.name = NameEdit()
        suggest = QtWidgets.QPushButton("Suggest from offsets")
        suggest.clicked.connect(lambda: self.name.setText(suggested_confocal_name(*self.offsets.xyz_m())))
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.name)
        row.addWidget(suggest)
        self.stl = StlPicker()
        self.form.addRow("TCP offset", self.offsets)
        self.form.addRow("Config name", row)
        self.form.addRow("Sensor STL", self.stl)
        self.watch(self.name, self.stl, self.offsets)

    def plan(self) -> Plan:
        x, y, z = self.offsets.xyz_m()
        spec = ConfocalSpec(self.name.text(), self.stl.source(), x, y, z)
        cs = self.importer.plan_confocal(spec)
        return cs, C.CONFOCAL_VIEW, lambda b: C.select_confocal(b, spec.name)

    def created_name(self) -> str:
        return self.name.text()


# ------------------------------------------------------------------- rename
class RenameDialog(QtWidgets.QDialog):
    """Asks for the new name, plans the rename and applies it after confirmation."""

    def __init__(self, repo: RepoPaths, catalog: Catalog, target: RenameTarget, parent=None):
        super().__init__(parent)
        self.repo, self.catalog, self.target = repo, catalog, target
        self.new_name: str | None = None
        where = f" of '{target.parent}'" if target.parent else ""
        self.setWindowTitle(f"Rename {target.label}")
        self.resize(520, 0)

        form = QtWidgets.QFormLayout()
        form.addRow("Current name", QtWidgets.QLabel(f"<b>{html.escape(target.name)}</b>{html.escape(where)}"))
        self.name = NameEdit()
        self.name.setText(target.name)
        self.name.selectAll()
        form.addRow("New name", self.name)
        self.rename_cf = None
        if target.has_calibration_file:
            self.rename_cf = QtWidgets.QCheckBox(f"Also rename the calibration file CF_{target.name}.json")
            self.rename_cf.setChecked(True)
            self.rename_cf.setToolTip("Only done if the entry uses CF_<name>.json and no other entry shares it")
            form.addRow("", self.rename_cf)
        info = QtWidgets.QLabel(
            "The entry is renamed in its config file and in the bringup file(s). "
            "Other places that still mention the old name are listed before anything is changed.")
        info.setWordWrap(True)
        info.setStyleSheet("color:#555")

        buttons = QtWidgets.QDialogButtonBox()
        self.ok = buttons.addButton("Rename…", QtWidgets.QDialogButtonBox.ButtonRole.AcceptRole)
        buttons.addButton(QtWidgets.QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self._apply)
        buttons.rejected.connect(self.reject)
        self.name.textChanged.connect(self._update_ok)
        self._update_ok()

        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(form)
        layout.addWidget(info)
        layout.addWidget(buttons)

    def _update_ok(self) -> None:
        self.ok.setEnabled(self.name.is_valid() and self.name.text() != self.target.name)

    def _apply(self) -> None:
        new = self.name.text()
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.CursorShape.WaitCursor)
        try:
            cs = ComponentRenamer(self.repo, self.catalog).plan_rename(
                self.target, new, rename_calibration=self.rename_cf is None or self.rename_cf.isChecked())
        except (ImportValidationError, ChangeSetError) as exc:
            QtWidgets.QApplication.restoreOverrideCursor()
            QtWidgets.QMessageBox.warning(self, "Cannot rename", str(exc))
            return
        QtWidgets.QApplication.restoreOverrideCursor()
        if apply_changeset(self, cs, "Rename"):
            self.new_name = new
            self.accept()


# ----------------------------------------------------------------- settings
class SettingsDialog(QtWidgets.QDialog):
    def __init__(self, settings: Settings, parent=None, first_start: bool = False):
        super().__init__(parent)
        self.setWindowTitle("Repository settings")
        self.resize(780, 300)
        self.settings = settings
        self.repo_paths: RepoPaths | None = None

        self.repo = self._path_row(settings.pm_robot_repo, directory=True)
        self.smarpod = self._path_row(settings.smarpod_description, directory=True)
        self.real = self._path_row(settings.real_hw_bringup, directory=False)
        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)

        form = QtWidgets.QFormLayout(self)
        if first_start:
            form.addRow(QtWidgets.QLabel("Select the <b>match_pm_robot</b> repository to start."))
        form.addRow("match_pm_robot repository *", self.repo[0])
        form.addRow("smaract_hexapod_description\n(empty = search next to repo)", self.smarpod[0])
        form.addRow("Real-hardware bringup file\n(pm_robot_bringup_config.yaml on the robot)", self.real[0])
        form.addRow(self.info)
        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.StandardButton.Ok
                                             | QtWidgets.QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self._accept)
        buttons.rejected.connect(self.reject)
        form.addRow(buttons)
        for edit in (self.repo[1], self.smarpod[1], self.real[1]):
            edit.textChanged.connect(self._validate)
        self._validate()

    def _path_row(self, value: str, directory: bool):
        widget = QtWidgets.QWidget()
        edit = QtWidgets.QLineEdit(value)
        button = QtWidgets.QPushButton("…")
        button.setFixedWidth(30)

        def browse():
            if directory:
                path = QtWidgets.QFileDialog.getExistingDirectory(self, "Select folder", edit.text())
            else:
                path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Select bringup file", edit.text(),
                                                                "YAML (*.yaml *.yml)")
            if path:
                edit.setText(path)

        button.clicked.connect(browse)
        layout = QtWidgets.QHBoxLayout(widget)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(edit)
        layout.addWidget(button)
        return widget, edit

    def _validate(self) -> bool:
        try:
            paths = RepoPaths.create(self.repo[1].text().strip(), self.smarpod[1].text().strip() or None,
                                     self.real[1].text().strip() or None)
        except RepoError as exc:
            self.info.setText(f"<span style='color:#c00'>{exc}</span>")
            self.repo_paths = None
            return False
        lines = [f"<span style='color:#060'>Repository OK: {paths.pm_robot}</span>"]
        lines.append(f"Smarpod model: {paths.smarpod}" if paths.smarpod
                     else "<span style='color:#b35900'>Smarpod model not found - smarpod tab disabled</span>")
        if paths.real_hw_bringup is None:
            lines.append("<span style='color:#b35900'>No real-hardware bringup file: you will be warned before "
                         "every import that only the repository bringup is updated.</span>")
        self.info.setText("<br>".join(lines))
        self.repo_paths = paths
        return True

    def _accept(self) -> None:
        if not self._validate():
            return
        self.settings.pm_robot_repo = self.repo[1].text().strip()
        self.settings.smarpod_description = self.smarpod[1].text().strip()
        self.settings.real_hw_bringup = self.real[1].text().strip()
        self.settings.save()
        self.accept()

