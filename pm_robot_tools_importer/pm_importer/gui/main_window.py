"""Main window and application entry point."""

from __future__ import annotations

import os
import sys

os.environ.setdefault("QT_API", "pyqt6")

from qtpy import QtWidgets  # noqa: E402

from ..core.catalog import Catalog  # noqa: E402
from ..core.repo import RepoError, RepoPaths  # noqa: E402
from ..core.scene import SceneBuilder  # noqa: E402
from ..core.settings import Settings  # noqa: E402
from .dialogs import SettingsDialog  # noqa: E402
from .tabs import AppContext, GonioTab, MeasurementTab, SmarpodTab, ToolsTab  # noqa: E402


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, settings: Settings, repo: RepoPaths):
        super().__init__()
        self.settings = settings
        self.setWindowTitle("PM Robot Tools Importer")
        self.resize(1500, 900)
        self._build_menu()
        self._load(repo)

    def _build_menu(self) -> None:
        menu = self.menuBar().addMenu("&File")
        menu.addAction("Settings…", self._open_settings)
        menu.addAction("Consistency report…", self._report)
        menu.addAction("Reload", lambda: self._load(self.ctx.repo))
        menu.addSeparator()
        menu.addAction("Quit", self.close)

    def _load(self, repo: RepoPaths) -> None:
        old = self.centralWidget()
        if old is not None:
            for tab in old.findChildren(QtWidgets.QWidget):
                viewer = getattr(tab, "viewer", None)
                if viewer is not None:
                    viewer.close_viewer()
            old.deleteLater()
        self.ctx = AppContext(repo, Catalog(repo), SceneBuilder(repo), self._catalog_changed)
        self.tabs = QtWidgets.QTabWidget()
        for label, cls in (("Tools", ToolsTab), ("Goniometer", GonioTab), ("Measurement", MeasurementTab),
                           ("Smarpod", SmarpodTab)):
            self.tabs.addTab(cls(self.ctx), label)
        self.tabs.currentChanged.connect(lambda i: self.tabs.widget(i).ensure_loaded())
        self.setCentralWidget(self.tabs)
        self.tabs.widget(0).ensure_loaded()

        status = f"Repository: {repo.pm_robot}   |   Smarpod: {repo.smarpod or 'not found'}   |   "
        if repo.real_hw_bringup:
            status += f"Real-HW bringup: {repo.real_hw_bringup}"
        else:
            status += "Real-HW bringup: NOT SET (only the repository bringup is updated)"
        self.statusBar().showMessage(status)

    def _catalog_changed(self) -> None:
        self.ctx.catalog.reload()
        for idx in range(self.tabs.count()):
            tab = self.tabs.widget(idx)
            if tab is not self.tabs.currentWidget() and getattr(tab, "_loaded", False):
                tab.refresh()

    def _open_settings(self) -> None:
        dialog = SettingsDialog(self.settings, self)
        if dialog.exec() == QtWidgets.QDialog.DialogCode.Accepted and dialog.repo_paths:
            self._load(dialog.repo_paths)

    def _report(self) -> None:
        issues = self.ctx.catalog.issues()
        text = "\n".join(issues) if issues else "No inconsistencies found."
        box = QtWidgets.QMessageBox(self)
        box.setWindowTitle("Consistency report")
        box.setText("Entries that are not in both the config files and the bringup file, or whose files are missing:")
        box.setDetailedText(text)
        box.setInformativeText(f"{len(issues)} finding(s)")
        box.exec()

    def closeEvent(self, event):  # noqa: N802 - Qt API
        for idx in range(self.tabs.count()):
            self.tabs.widget(idx).viewer.close_viewer()
        super().closeEvent(event)


def main() -> int:
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("PM Robot Tools Importer")
    settings = Settings.load()
    try:
        repo = RepoPaths.create(settings.pm_robot_repo, settings.smarpod_description or None,
                                settings.real_hw_bringup or None)
    except RepoError:
        dialog = SettingsDialog(settings, first_start=True)
        if dialog.exec() != QtWidgets.QDialog.DialogCode.Accepted or dialog.repo_paths is None:
            return 0
        repo = dialog.repo_paths
    window = MainWindow(settings, repo)
    window.show()
    return app.exec()
