"""Reusable input widgets for the add dialogs. Lengths are entered in mm, angles in degrees."""

from __future__ import annotations

from pathlib import Path

from qtpy import QtCore, QtGui, QtWidgets

from ..core.importer import NAME_RE, MeshSource, Offsets
from ..core.inertia import DEFAULT_MIN_INERTIA, Inertial, from_config, from_mesh
from ..core.mesh_check import inspect_stl

COLORS = ["white", "grey", "black", "blue", "brown", "green", "match_green", "orange", "red"]
_LAST_DIR = {"path": str(Path.home())}


def mm_spin(value: float = 0.0, minimum: float = -1000.0, maximum: float = 1000.0) -> QtWidgets.QDoubleSpinBox:
    spin = QtWidgets.QDoubleSpinBox()
    spin.setRange(minimum, maximum)
    spin.setDecimals(4)
    spin.setSingleStep(0.1)
    spin.setSuffix(" mm")
    spin.setValue(value)
    spin.setKeyboardTracking(False)
    return spin


def deg_spin(value: float = 0.0) -> QtWidgets.QDoubleSpinBox:
    spin = QtWidgets.QDoubleSpinBox()
    spin.setRange(-360.0, 360.0)
    spin.setDecimals(4)
    spin.setSuffix(" °")
    spin.setValue(value)
    spin.setKeyboardTracking(False)
    return spin


class NameEdit(QtWidgets.QLineEdit):
    def __init__(self, placeholder: str = "", parent=None):
        super().__init__(parent)
        self.setPlaceholderText(placeholder)
        self.setValidator(QtGui.QRegularExpressionValidator(QtCore.QRegularExpression(r"[A-Za-z][A-Za-z0-9_]*")))

    def is_valid(self) -> bool:
        return bool(NAME_RE.match(self.text()))


def dropped_stl(event) -> str | None:
    """Local path of the first .stl file in a drag/drop event, else None."""
    mime = event.mimeData()
    if not mime.hasUrls():
        return None
    for url in mime.urls():
        path = url.toLocalFile()
        if path and path.lower().endswith(".stl"):
            return path
    return None


class StlLineEdit(QtWidgets.QLineEdit):
    """Line edit that accepts an STL file dropped from the file explorer."""

    fileDropped = QtCore.Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAcceptDrops(True)

    def dragEnterEvent(self, event):  # noqa: N802 - Qt API
        if dropped_stl(event):
            self.setStyleSheet("background:#e3f1e3; border:1px dashed #2a8a2a")
            event.acceptProposedAction()
        else:
            event.ignore()

    def dragMoveEvent(self, event):  # noqa: N802 - Qt API
        if dropped_stl(event):
            event.acceptProposedAction()
        else:
            event.ignore()

    def dragLeaveEvent(self, event):  # noqa: N802 - Qt API
        self.setStyleSheet("")
        super().dragLeaveEvent(event)

    def dropEvent(self, event):  # noqa: N802 - Qt API
        self.setStyleSheet("")
        path = dropped_stl(event)
        if path:
            event.acceptProposedAction()
            self.setText(path)
            self.fileDropped.emit(path)
        else:
            event.ignore()


class StlPicker(QtWidgets.QWidget):
    """Visual STL, optional separate collision STL and mm -> m conversion."""

    changed = QtCore.Signal()

    def __init__(self, allow_collision: bool = True, parent=None):
        super().__init__(parent)
        self.setAcceptDrops(True)  # dropping anywhere on the picker sets the visual STL
        self.visual = StlLineEdit()
        self.visual.setPlaceholderText("Drop an STL file here or click …")
        self.visual.setToolTip("STL exported in the frame shown in the preview (see hint above)")
        browse = QtWidgets.QPushButton("…")
        browse.setFixedWidth(30)
        browse.clicked.connect(lambda: self._browse(self.visual))
        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)
        self.mm = QtWidgets.QCheckBox("STL is in mm - convert to m on import")

        self.use_collision = QtWidgets.QCheckBox("Separate collision STL")
        self.collision = StlLineEdit()
        self.collision.setPlaceholderText("Drop the collision STL here or click …")
        cbrowse = QtWidgets.QPushButton("…")
        cbrowse.setFixedWidth(30)
        cbrowse.clicked.connect(lambda: self._browse(self.collision))
        self._collision_row = QtWidgets.QWidget()
        crow = QtWidgets.QHBoxLayout(self._collision_row)
        crow.setContentsMargins(0, 0, 0, 0)
        crow.addWidget(self.collision)
        crow.addWidget(cbrowse)
        self._collision_row.setVisible(False)
        self.use_collision.toggled.connect(self._collision_row.setVisible)
        self.use_collision.toggled.connect(lambda _: self.changed.emit())
        self.use_collision.setVisible(allow_collision)

        row = QtWidgets.QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        row.addWidget(self.visual)
        row.addWidget(browse)
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(row)
        layout.addWidget(self.info)
        layout.addWidget(self.mm)
        layout.addWidget(self.use_collision)
        layout.addWidget(self._collision_row)

        self.visual.editingFinished.connect(self._on_visual_changed)
        self.visual.fileDropped.connect(lambda path: self._remember_dir(path) or self._on_visual_changed())
        self.collision.editingFinished.connect(self.changed.emit)
        self.collision.fileDropped.connect(lambda path: self._remember_dir(path) or self.changed.emit())
        self.mm.toggled.connect(lambda _: self.changed.emit())

    # drops on the rest of the picker (info text, checkboxes) go to the visual STL
    def dragEnterEvent(self, event):  # noqa: N802 - Qt API
        if dropped_stl(event):
            event.acceptProposedAction()
        else:
            event.ignore()

    def dropEvent(self, event):  # noqa: N802 - Qt API
        path = dropped_stl(event)
        if path:
            event.acceptProposedAction()
            self._remember_dir(path)
            self.set_path(path)

    @staticmethod
    def _remember_dir(path: str) -> None:
        _LAST_DIR["path"] = str(Path(path).parent)

    def _browse(self, target: QtWidgets.QLineEdit) -> None:
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Select STL", _LAST_DIR["path"], "STL (*.stl *.STL)")
        if path:
            _LAST_DIR["path"] = str(Path(path).parent)
            target.setText(path)
            if target is self.visual:
                self._on_visual_changed()
            else:
                self.changed.emit()

    def _on_visual_changed(self) -> None:
        path = self.visual.text().strip()
        if path:
            info = inspect_stl(path)
            color = "#060" if info.ok and not info.messages else "#b60" if info.ok else "#c00"
            self.info.setText(f"<span style='color:{color}'>{info.summary()}</span>")
            if info.ok:
                self.mm.setChecked(info.likely_mm)
        else:
            self.info.clear()
        self.changed.emit()

    def path(self) -> Path | None:
        text = self.visual.text().strip()
        return Path(text) if text else None

    @property
    def scale(self) -> float:
        return 0.001 if self.mm.isChecked() else 1.0

    def source(self) -> MeshSource:
        visual = self.path()
        if visual is None:
            raise ValueError("Select an STL file")
        collision = None
        if self.use_collision.isChecked() and self.collision.text().strip():
            collision = Path(self.collision.text().strip())
        return MeshSource(visual, collision, self.scale)

    def set_path(self, path: str) -> None:
        self.visual.setText(path)
        self._on_visual_changed()


class OffsetsEditor(QtWidgets.QWidget):
    changed = QtCore.Signal()

    def __init__(self, rotations: bool = True, parent=None):
        super().__init__(parent)
        self.spins = {k: mm_spin() for k in ("x", "y", "z")}
        if rotations:
            self.spins.update({k: deg_spin() for k in ("rx", "ry", "rz")})
        layout = QtWidgets.QGridLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        for idx, (key, spin) in enumerate(self.spins.items()):
            layout.addWidget(QtWidgets.QLabel(key), idx // 3, (idx % 3) * 2)
            layout.addWidget(spin, idx // 3, (idx % 3) * 2 + 1)
            spin.valueChanged.connect(lambda _=None: self.changed.emit())

    def offsets(self) -> Offsets:
        values = {k: s.value() for k, s in self.spins.items()}
        return Offsets(x=values["x"] / 1000, y=values["y"] / 1000, z=values["z"] / 1000,
                       rx=values.get("rx", 0.0), ry=values.get("ry", 0.0), rz=values.get("rz", 0.0))

    def xyz_m(self) -> tuple[float, float, float]:
        return tuple(self.spins[k].value() / 1000 for k in ("x", "y", "z"))


class InertiaEditor(QtWidgets.QGroupBox):
    """Either copies the inertial block of an existing entry or computes it from the STL."""

    changed = QtCore.Signal()

    def __init__(self, title: str, candidates: list[tuple[str, dict]], stl: StlPicker, parent=None):
        super().__init__(title, parent)
        self._stl = stl
        self.copy_radio = QtWidgets.QRadioButton("Copy from existing entry (safe for Gazebo)")
        self.compute_radio = QtWidgets.QRadioButton("Compute from STL")
        self.candidates = QtWidgets.QComboBox()
        for label, entry in candidates:
            self.candidates.addItem(label, entry)
        self.mass = QtWidgets.QDoubleSpinBox()
        self.mass.setRange(0.001, 100000)
        self.mass.setDecimals(3)
        self.mass.setSuffix(" g")
        self.mass.setValue(10.0)
        self.min_inertia = QtWidgets.QDoubleSpinBox()
        self.min_inertia.setDecimals(9)
        self.min_inertia.setRange(0.0, 1.0)
        self.min_inertia.setSingleStep(1e-6)
        self.min_inertia.setValue(DEFAULT_MIN_INERTIA)
        self.min_inertia.setToolTip("Gazebo becomes unstable with very small inertias. "
                                    "Diagonal values below this are raised.")
        self.result = QtWidgets.QLabel()
        self.result.setWordWrap(True)
        self.result.setStyleSheet("color:#555")

        form = QtWidgets.QFormLayout(self)
        form.addRow(self.copy_radio)
        form.addRow("Entry", self.candidates)
        form.addRow(self.compute_radio)
        form.addRow("Mass", self.mass)
        form.addRow("Min. inertia [kg m²]", self.min_inertia)
        form.addRow(self.result)

        if candidates:
            self.copy_radio.setChecked(True)
        else:
            self.copy_radio.setEnabled(False)
            self.compute_radio.setChecked(True)
        for signal in (self.copy_radio.toggled, self.candidates.currentIndexChanged, self.mass.valueChanged,
                       self.min_inertia.valueChanged, stl.changed):
            signal.connect(self._update)
        self._update()

    def _update(self, *_):
        compute = self.compute_radio.isChecked()
        self.candidates.setEnabled(not compute)
        self.mass.setEnabled(compute)
        self.min_inertia.setEnabled(compute)
        try:
            inertial = self.inertial()
            self.result.setText(f"mass {inertial.mass:.4g} kg, ixx {inertial.ixx:.3g}, iyy {inertial.iyy:.3g}, "
                                f"izz {inertial.izz:.3g} ({inertial.source})")
        except Exception as exc:  # noqa: BLE001 - shown in the dialog
            self.result.setText(str(exc))
        self.changed.emit()

    def inertial(self) -> Inertial:
        if self.compute_radio.isChecked():
            path = self._stl.path()
            if path is None:
                raise ValueError("Select an STL to compute the inertia")
            return from_mesh(path, self.mass.value() / 1000.0, self._stl.scale, self.min_inertia.value())
        entry = self.candidates.currentData()
        if not entry:
            return Inertial()
        return from_config(entry, f"copied from {self.candidates.currentText()}")


def color_combo(default: str) -> QtWidgets.QComboBox:
    combo = QtWidgets.QComboBox()
    combo.addItems(COLORS)
    combo.setCurrentText(default)
    return combo
