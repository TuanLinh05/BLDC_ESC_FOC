"""Launcher for BLDC ESC Studio - Editorial Variant (gemini-frontend-design)."""
from __future__ import annotations

import sys

from PyQt6.QtWidgets import QApplication

from esc_gui_gemini.main_window import EscGeminiMainWindow


def main() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("BLDC ESC Studio - Editorial Demo")
    window = EscGeminiMainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
