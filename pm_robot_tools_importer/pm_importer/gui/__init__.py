import os

# qtpy picks the binding from QT_API; default to PyQt6 (PyQt5 / PySide6 work as well).
os.environ.setdefault("QT_API", "pyqt6")
