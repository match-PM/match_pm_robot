"""3D viewer for a core.scene.Scene (pyvista / VTK embedded in Qt)."""

from __future__ import annotations

from pyvistaqt import QtInteractor
from qtpy import QtCore, QtWidgets

from ..core.scene import Scene
from .render import render_scene, reset_camera


class Viewer(QtWidgets.QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._scene: Scene | None = None
        self._last_root: str | None = None  # camera is kept while this stays the same

        self.plotter = QtInteractor(self)
        self.plotter.set_background("white", top="#dce6f0")
        self.plotter.add_axes(line_width=2)

        self.show_frames = QtWidgets.QCheckBox("Frames")
        self.show_frames.setChecked(True)
        self.show_context = QtWidgets.QCheckBox("Surroundings")
        self.show_context.setChecked(True)
        self.transparent = QtWidgets.QCheckBox("Transparent")
        self.collision = QtWidgets.QCheckBox("Collision")
        self.collision.setToolTip("Show the collision meshes instead of the visual meshes")
        reset = QtWidgets.QPushButton("Reset view")
        for box in (self.show_frames, self.show_context, self.transparent, self.collision):
            box.toggled.connect(lambda _=None: self.redraw(reset_camera=False))
        reset.clicked.connect(self.reset_camera)

        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)

        bar = QtWidgets.QHBoxLayout()
        for widget in (self.show_frames, self.show_context, self.transparent, self.collision):
            bar.addWidget(widget)
        bar.addStretch(1)
        bar.addWidget(reset)

        legend = QtWidgets.QLabel(
            "<span style='color:#f28c1a'>&#9632;</span> selected &nbsp; "
            "<span style='color:#268cd9'>&#9632;</span> second part &nbsp; "
            "<span style='color:#999'>&#9632;</span> surroundings &nbsp; "
            "axes: <span style='color:#d91a1a'>x</span> <span style='color:#1ab31a'>y</span> "
            "<span style='color:#1a40e6'>z</span>")

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(bar)
        layout.addWidget(self.plotter.interactor, 1)
        layout.addWidget(legend)
        layout.addWidget(self.status)

    # ---------------------------------------------------------------- API
    def set_scene(self, scene: Scene | None, reset_camera: bool | None = None) -> None:
        """reset_camera=None: only reset when the reference frame differs from the previous scene."""
        if reset_camera is None:
            reset_camera = scene is not None and scene.root != self._last_root
        if scene is not None and scene.root:
            self._last_root = scene.root
        self._scene = scene
        self.redraw(reset_camera)

    def clear(self, message: str = "") -> None:
        self._scene = None
        self.plotter.clear_actors()
        self.status.setText(message)
        self.plotter.render()

    def reset_camera(self) -> None:
        reset_camera(self.plotter, self._scene)
        self.plotter.render()

    def close_viewer(self) -> None:
        self.plotter.close()

    # ------------------------------------------------------------ drawing
    def redraw(self, reset_camera: bool = False) -> None:
        self.plotter.clear_actors()
        scene = self._scene
        if scene is None:
            self.plotter.render()
            return
        messages = render_scene(self.plotter, scene, self.show_frames.isChecked(),
                                self.show_context.isChecked(), self.transparent.isChecked(),
                                self.collision.isChecked())
        self.status.setText("<br>".join(messages))
        if reset_camera:
            self.reset_camera()
        else:
            self.plotter.render()
