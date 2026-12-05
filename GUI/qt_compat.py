"""Qt 6 / Qt 5 compatibility layer (PySide6 primary, PyQt6 / PyQt5 fallback).

Ensures consistent imports, Signal/Slot aliases, scoped enums, and file dialog
tuple unpacking across modern Qt bindings, and synchronizes ``pyqtgraph`` to the
selected Qt library before ``pyqtgraph`` is imported.
"""

from __future__ import annotations

import os
from typing import Any

QT_API: str = ""

_forced = os.environ.get("QT_API", "").strip()

if _forced.lower() in ("pyside6", "") and not QT_API:
    try:
        from PySide6 import QtCore, QtGui, QtWidgets  # type: ignore[import-not-found]

        Signal = QtCore.Signal
        Slot = QtCore.Slot
        Property = QtCore.Property
        QT_API = "PySide6"
    except ImportError:
        if _forced.lower() == "pyside6":
            raise

if not QT_API and _forced.lower() in ("pyqt6", ""):
    try:
        from PyQt6 import QtCore, QtGui, QtWidgets  # type: ignore[import-not-found]

        Signal = QtCore.pyqtSignal
        Slot = QtCore.pyqtSlot
        Property = QtCore.pyqtProperty
        QT_API = "PyQt6"
    except ImportError:
        if _forced.lower() == "pyqt6":
            raise

if not QT_API and _forced.lower() in ("pyqt5", ""):
    try:
        from PyQt5 import QtCore, QtGui, QtWidgets  # type: ignore[import-not-found]

        Signal = QtCore.pyqtSignal
        Slot = QtCore.pyqtSlot
        Property = QtCore.pyqtProperty
        QT_API = "PyQt5"
    except ImportError as exc:
        raise ImportError(
            "MultiMoVR GUI requires PySide6 (recommended), PyQt6, or PyQt5. "
            "Install with: uv pip install PySide6 pyqtgraph"
        ) from exc

os.environ.setdefault("PYQTGRAPH_QT_LIB", QT_API)


def exec_app(app: QtWidgets.QApplication) -> int:
    """Run the Qt application event loop across Qt5/Qt6."""
    fn = getattr(app, "exec", None) or getattr(app, "exec_")
    return int(fn())


def exec_dialog(dialog: QtWidgets.QDialog) -> int:
    """Run a modal QDialog event loop across Qt5/Qt6."""
    fn = getattr(dialog, "exec", None) or getattr(dialog, "exec_")
    return int(fn())


def get_open_filename(
    parent: QtWidgets.QWidget | None,
    caption: str = "Open file",
    directory: str = "",
    file_filter: str = "All Files (*)",
) -> str:
    """Open a file selection dialog and return the chosen path string (or '')."""
    result: Any = QtWidgets.QFileDialog.getOpenFileName(
        parent, caption, directory, file_filter
    )
    if isinstance(result, tuple):
        return str(result[0] or "")
    return str(result or "")


def get_save_filename(
    parent: QtWidgets.QWidget | None,
    caption: str = "Save file as",
    directory: str = "",
    file_filter: str = "All Files (*)",
) -> str:
    """Open a save-file dialog and return the chosen path string (or '')."""
    result: Any = QtWidgets.QFileDialog.getSaveFileName(
        parent, caption, directory, file_filter
    )
    if isinstance(result, tuple):
        return str(result[0] or "")
    return str(result or "")


def get_existing_directory(
    parent: QtWidgets.QWidget | None,
    caption: str = "Select Directory",
    directory: str = "",
) -> str:
    """Open a directory selection dialog and return the chosen path string."""
    result: Any = QtWidgets.QFileDialog.getExistingDirectory(
        parent, caption, directory
    )
    return str(result or "")


def dialog_button(
    button_box: QtWidgets.QDialogButtonBox, name: str
) -> QtWidgets.QPushButton | None:
    """Retrieve a standard button from a QDialogButtonBox across Qt5/Qt6."""
    std_enum = getattr(QtWidgets.QDialogButtonBox, "StandardButton", None)
    if std_enum is not None and hasattr(std_enum, name):
        role = getattr(std_enum, name)
    else:
        role = getattr(QtWidgets.QDialogButtonBox, name)
    return button_box.button(role)


def match_fixed_string() -> Any:
    """Return Qt.MatchFlag.MatchFixedString across Qt5/Qt6."""
    match_flag = getattr(QtCore.Qt, "MatchFlag", None)
    if match_flag is not None:
        return match_flag.MatchFixedString
    return QtCore.Qt.MatchFixedString


__all__ = [
    "QT_API",
    "QtCore",
    "QtGui",
    "QtWidgets",
    "Signal",
    "Slot",
    "Property",
    "exec_app",
    "exec_dialog",
    "get_open_filename",
    "get_save_filename",
    "get_existing_directory",
    "dialog_button",
    "match_fixed_string",
]
