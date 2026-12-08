"""Launcher for BLDC ESC Studio - Council Demo GUI."""
from __future__ import annotations

import sys

from PyQt6.QtWidgets import QApplication

from esc_gui.main_window import EscDebugMainWindow


def main() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("BLDC ESC Studio - Demo 6-Step & FOC")
    window = EscDebugMainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
