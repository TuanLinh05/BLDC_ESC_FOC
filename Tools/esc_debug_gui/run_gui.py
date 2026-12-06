"""Launcher for ESC_BTL_01122026 Bring-Up Debug GUI."""
from __future__ import annotations

import sys

from PyQt6.QtWidgets import QApplication

from esc_gui.main_window import EscDebugMainWindow


def main() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("ESC_BTL_01122026 Debug GUI")
    window = EscDebugMainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
