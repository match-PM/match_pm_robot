"""The four category tabs: list of available configurations + 3D view + add buttons."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import yaml
from qtpy import QtCore, QtGui, QtWidgets

from ..core import components as C
from ..core.catalog import Catalog, Item
from ..core.renamer import RenameTarget
from ..core.repo import RepoPaths
from ..core.scene import SceneBuilder
from . import dialogs as D
from .viewer import Viewer

ISSUE_BRUSH = QtGui.QBrush(QtGui.QColor("#b35900"))


@dataclass
class AppContext:
    repo: RepoPaths
    catalog: Catalog
    builder: SceneBuilder
    changed: Callable[[], None]   # call after an import so all tabs reload


@dataclass
class Mode:
    label: str
    items: Callable[[], list[Item]]
    nested: bool                                       # tools with tips/jaws
    view: C.ViewSpec
    select: Callable[[Item, Item | None], Callable[[dict], None]]
    actions: list[tuple[str, Callable[[], None], bool]]  # (label, callback, needs a selected parent)
    rename: Callable[[Item, Item | None], RenameTarget] | None = None  # what 'Rename selected' renames


class CategoryTab(QtWidgets.QWidget):
    def __init__(self, ctx: AppContext, parent=None):
        super().__init__(parent)
        self.ctx = ctx
        self.modes: list[Mode] = self.build_modes()

        self.mode = QtWidgets.QComboBox()
        self.mode.addItems([m.label for m in self.modes])
        self.mode.setVisible(len(self.modes) > 1)
        self.tree = QtWidgets.QTreeWidget()
        self.tree.setHeaderLabels(["Configuration", "Status"])
        self.tree.header().setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        self.details = QtWidgets.QPlainTextEdit()
        self.details.setReadOnly(True)
        self.details.setMaximumHeight(220)
        self.details.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont))
        self.action_box = QtWidgets.QVBoxLayout()
        self.notice = QtWidgets.QLabel()
        self.notice.setWordWrap(True)

        left = QtWidgets.QWidget()
        llayout = QtWidgets.QVBoxLayout(left)
        llayout.addWidget(self.mode)
        llayout.addWidget(self.notice)
        llayout.addWidget(self.tree, 1)
        llayout.addWidget(QtWidgets.QLabel("Config entry:"))
        llayout.addWidget(self.details)
        llayout.addLayout(self.action_box)

        self.viewer = Viewer()
        splitter = QtWidgets.QSplitter()
        splitter.addWidget(left)
        splitter.addWidget(self.viewer)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([380, 1000])
        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(splitter)

        self._buttons: list[tuple[QtWidgets.QPushButton, bool]] = []
        self.rename_button: QtWidgets.QPushButton | None = None
        self.mode.currentIndexChanged.connect(lambda _: self.refresh())
        self.tree.currentItemChanged.connect(lambda *_: self._on_selection())
        self._loaded = False

    # ---------------------------------------------------------- to override
    def build_modes(self) -> list[Mode]:
        raise NotImplementedError

    # ------------------------------------------------------------- helpers
    @property
    def current_mode(self) -> Mode:
        return self.modes[max(self.mode.currentIndex(), 0)]

    def ensure_loaded(self) -> None:
        if not self._loaded:
            self._loaded = True
            self.refresh()

    def refresh(self, select: str | None = None) -> None:
        mode = self.current_mode
        previous = select or self._selected_name()
        self.tree.blockSignals(True)
        self.tree.clear()
        target = None
        for item in mode.items():
            node = self._node(item, self.tree)
            for child in item.children:
                cnode = self._node(child, node)
                if previous in (child.name, f"{item.name}/{child.name}"):
                    target = cnode
            if previous == item.name and target is None:
                target = node
        self.tree.expandAll()
        self.tree.blockSignals(False)
        self._rebuild_actions(mode)
        if target is None and self.tree.topLevelItemCount():
            nodes = [self.tree.topLevelItem(i) for i in range(self.tree.topLevelItemCount())]
            target = next((n for n in nodes if n.text(0) != "empty"), nodes[0])
            if mode.nested and target.childCount():
                target = target.child(0)
        if target is not None:
            self.tree.setCurrentItem(target)
        else:
            self.viewer.clear("Nothing to show")
        self._on_selection()

    @staticmethod
    def _node(item: Item, parent) -> QtWidgets.QTreeWidgetItem:
        node = QtWidgets.QTreeWidgetItem(parent, [item.name, item.status])
        node.setData(0, QtCore.Qt.ItemDataRole.UserRole, item)
        if item.status:
            node.setForeground(1, ISSUE_BRUSH)
            node.setToolTip(1, item.status)
        return node

    def _selected(self) -> tuple[Item | None, Item | None]:
        node = self.tree.currentItem()
        if node is None:
            return None, None
        item = node.data(0, QtCore.Qt.ItemDataRole.UserRole)
        parent = node.parent()
        if parent is not None:
            return parent.data(0, QtCore.Qt.ItemDataRole.UserRole), item
        return item, None

    def _selected_name(self) -> str | None:
        parent, child = self._selected()
        if child is not None:
            return f"{parent.name}/{child.name}"
        return parent.name if parent else None

    def _rebuild_actions(self, mode: Mode) -> None:
        while self.action_box.count():
            widget = self.action_box.takeAt(0).widget()
            if widget:
                widget.deleteLater()
        self._buttons = []
        for label, callback, needs_parent in mode.actions:
            button = QtWidgets.QPushButton(label)
            # clicked(bool) would otherwise be passed into the callback (e.g. as its default argument)
            button.clicked.connect(lambda _checked=False, cb=callback: cb())
            self.action_box.addWidget(button)
            self._buttons.append((button, needs_parent))
        self.rename_button = None
        if mode.rename is not None:
            self.rename_button = QtWidgets.QPushButton("Rename selected…")
            self.rename_button.setToolTip("Renames the entry in the config file and in the bringup file(s)")
            self.rename_button.clicked.connect(lambda _checked=False: self._rename())
            self.action_box.addWidget(self.rename_button)

    def _on_selection(self) -> None:
        parent, child = self._selected()
        for button, needs_parent in self._buttons:
            button.setEnabled(not needs_parent or (parent is not None and parent.in_config))
        if self.rename_button is not None:
            selected = child or parent
            self.rename_button.setEnabled(selected is not None and selected.in_config and selected.name != "empty")
        if parent is None:
            self.details.clear()
            return
        mode = self.current_mode
        shown = child or parent
        self.details.setPlainText(yaml.safe_dump({shown.name: shown.config}, sort_keys=False)
                                  if shown.config else f"'{shown.name}' has no entry in the config file")
        if mode.nested and child is None:
            child = next((c for c in parent.children if c.in_config), None)
        if not parent.in_config or (mode.nested and (child is None or not child.in_config)):
            self.viewer.clear("This configuration is listed in the bringup but missing in the config file.")
            return
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.CursorShape.WaitCursor)
        try:
            title = f"{parent.name} / {child.name}" if child else parent.name
            scene = self.ctx.builder.build(mode.view, mode.select(parent, child), title=title)
            self.viewer.set_scene(scene)
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()

    def _rename(self) -> None:
        parent, child = self._selected()
        mode = self.current_mode
        if parent is None or mode.rename is None:
            return
        target = mode.rename(parent, child)
        dialog = D.RenameDialog(self.ctx.repo, self.ctx.catalog, target, self)
        if dialog.exec() == QtWidgets.QDialog.DialogCode.Accepted and dialog.new_name:
            self.ctx.changed()
            if child is not None:
                self.refresh(f"{parent.name}/{dialog.new_name}")
            else:
                self.refresh(dialog.new_name)

    def run_dialog(self, dialog: D.AddDialog, select_parent: str | None = None) -> None:
        if dialog.exec() == QtWidgets.QDialog.DialogCode.Accepted and dialog.created:
            self.ctx.changed()
            self.refresh(f"{select_parent}/{dialog.created}" if select_parent else dialog.created)


# ----------------------------------------------------------------- tools tab
class ToolsTab(CategoryTab):
    def build_modes(self) -> list[Mode]:
        cat = lambda: self.ctx.catalog  # noqa: E731 - catalog is replaced after imports
        modes = [Mode("Vacuum tools", lambda: cat().vacuum_tools(), True, C.VACUUM_VIEW,
                      lambda p, c: lambda b: C.select_vacuum(b, p.name, c.name),
                      [("Add vacuum tool…", self._add_vacuum_tool, False),
                       ("Add tip to selected tool…", self._add_vacuum_tip, True)],
                      lambda p, c: RenameTarget("vacuum_tip", c.name, parent=p.name) if c
                      else RenameTarget("vacuum_tool", p.name))]
        for kind, spec in C.GRIPPERS.items():
            modes.append(Mode(spec.label, lambda k=kind: cat().grippers(k), True, spec.view,
                              lambda p, c, k=kind: lambda b: C.select_gripper(b, k, p.name, c.name),
                              [("Add jaws to selected gripper…", lambda k=kind: self._add_jaw(k), True)],
                              lambda p, c, k=kind: RenameTarget("jaw", c.name, parent=p.name, kind=k) if c
                              else RenameTarget("gripper", p.name, kind=k)))
        for kind, spec in C.DISPENSERS.items():
            modes.append(Mode(f"Dispense needles ({kind})", lambda k=kind: [
                i for i in cat().dispenser_tips(k) if i.name != "empty"], False, spec.view,
                lambda p, c, k=kind: lambda b: C.select_dispenser_tip(b, k, p.name),
                [("Add dispense needle…", self._add_dispenser_tip, False)],
                lambda p, c, k=kind: RenameTarget("dispenser_tip", p.name, kind=k)))
        return modes

    def _add_vacuum_tool(self):
        self.run_dialog(D.AddVacuumToolDialog(self.ctx.repo, self.ctx.catalog, self))

    def _add_vacuum_tip(self):
        tool, _ = self._selected()
        if tool:
            self.run_dialog(D.AddVacuumTipDialog(self.ctx.repo, self.ctx.catalog, tool.name, self), tool.name)

    def _add_jaw(self, kind: str):
        tool, _ = self._selected()
        if tool:
            self.run_dialog(D.AddJawDialog(self.ctx.repo, self.ctx.catalog, kind, tool.name, self), tool.name)

    def _add_dispenser_tip(self):
        self.run_dialog(D.AddDispenserTipDialog(self.ctx.repo, self.ctx.catalog, self))


# ---------------------------------------------------------------- chuck tabs
class _ChuckTab(CategoryTab):
    kinds: tuple[str, ...] = ()

    def build_modes(self) -> list[Mode]:
        modes = []
        for kind in self.kinds:
            spec = C.CHUCKS[kind]
            modes.append(Mode(spec.label + "s", lambda k=kind: self.ctx.catalog.chucks(k), False, spec.view,
                              lambda p, c, k=kind: lambda b: C.select_chuck(b, k, p.name),
                              [(f"Add {spec.label.lower()}…", lambda k=kind: self._add(k), False)],
                              lambda p, c, k=kind: RenameTarget("chuck", p.name, kind=k)))
        return modes

    def _add(self, kind: str):
        self.run_dialog(D.AddChuckDialog(self.ctx.repo, self.ctx.catalog, kind, self))


class GonioTab(_ChuckTab):
    kinds = ("gonio_left", "gonio_right")


class SmarpodTab(_ChuckTab):
    kinds = ("smarpod", "smarpod_center")

    def __init__(self, ctx: AppContext, parent=None):
        super().__init__(ctx, parent)
        if not ctx.repo.has_smarpod:
            self.notice.setText("<span style='color:#c00'>The smarpod model (smaract_hexapod_description) was not "
                                "found next to the repository. Set its path in File → Settings to view and add "
                                "smarpod chucks.</span>")
            self.setEnabled(False)

    def ensure_loaded(self) -> None:
        if self.ctx.repo.has_smarpod:
            super().ensure_loaded()


# ----------------------------------------------------------- measurement tab
class MeasurementTab(CategoryTab):
    def build_modes(self) -> list[Mode]:
        return [Mode("Confocal sensor head", lambda: self.ctx.catalog.confocal_heads(), False, C.CONFOCAL_VIEW,
                     lambda p, c: lambda b: C.select_confocal(b, p.name),
                     [("Add confocal sensor head config…", self._add, False)],
                     lambda p, c: RenameTarget("confocal", p.name))]

    def _add(self):
        self.run_dialog(D.AddConfocalDialog(self.ctx.repo, self.ctx.catalog, self))
