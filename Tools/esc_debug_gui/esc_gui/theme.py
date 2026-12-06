"""Design tokens and Light/Dark QSS themes following the Modern Enterprise Design System."""
from __future__ import annotations

from PyQt6.QtCore import QObject, pyqtSignal
from PyQt6.QtWidgets import QApplication, QWidget

# ─── Spacing (4px base grid) ─────────────────────────────────────────────────
SPACING_UNIT = 4
SPACING_XS = 4
SPACING_SM = 8
SPACING_MD = 16
SPACING_LG = 24
SPACING_XL = 32

# ─── Border Radius ───────────────────────────────────────────────────────────
RADIUS_SM = 2
RADIUS_DEFAULT = 4
RADIUS_MD = 6
RADIUS_LG = 8
RADIUS_FULL = 9999

# ─── Typography ──────────────────────────────────────────────────────────────
FONT_HEADING = "'Hanken Grotesk', 'Segoe UI', sans-serif"
FONT_BODY = "'Inter', 'Segoe UI', sans-serif"
FONT_MONO = "'JetBrains Mono', 'Cascadia Code', 'Consolas', monospace"

TYPO_HEADLINE_LG = (22, 600)
TYPO_HEADLINE_MD = (18, 600)
TYPO_HEADLINE_SM = (15, 600)
TYPO_BODY_MD = (13, 400)
TYPO_BODY_SM = (12, 400)
TYPO_LABEL_MD = (11, 600)
TYPO_LABEL_SM = (11, 500)

# ─── Light Palette Tokens ────────────────────────────────────────────────────
LIGHT_TOKENS = {
    "bg": "#faf9ff",
    "surface_lowest": "#ffffff",
    "surface_low": "#f1f3ff",
    "surface": "#e9edff",
    "surface_high": "#e1e8ff",
    "on_surface": "#051a3e",
    "on_surface_variant": "#434654",
    "outline": "#737685",
    "outline_variant": "#c3c6d6",
    "primary": "#003d9b",
    "primary_hover": "#0052cc",
    "on_primary": "#ffffff",
    "primary_fixed": "#dae2ff",
    "error": "#ba1a1a",
    "error_hover": "#93000a",
    "on_error": "#ffffff",
    "error_bg": "#ffdad6",
    "success": "#1e7d4a",
    "success_bg": "#d1fae5",
    "warning": "#b45309",
    "warning_bg": "#fef3c7",
    "plot_bg": "#ffffff",
    "plot_fg": "#051a3e",
    "plot_grid": "#c3c6d6",
}

# ─── Dark Palette Tokens ─────────────────────────────────────────────────────
DARK_TOKENS = {
    "bg": "#0B121F",
    "surface_lowest": "#161C27",
    "surface_low": "#1E2738",
    "surface": "#161C27",
    "surface_high": "#252D3D",
    "on_surface": "#edf0ff",
    "on_surface_variant": "#9ca3b8",
    "outline": "#3d4560",
    "outline_variant": "#252D3D",
    "primary": "#3b82f6",
    "primary_hover": "#60a5fa",
    "on_primary": "#0B121F",
    "primary_fixed": "#1e3a5f",
    "error": "#dc2626",
    "error_hover": "#b91c1c",
    "on_error": "#ffffff",
    "error_bg": "#451a1a",
    "success": "#34d399",
    "success_bg": "#064e3b",
    "warning": "#fbbf24",
    "warning_bg": "#451a03",
    "plot_bg": "#161C27",
    "plot_fg": "#edf0ff",
    "plot_grid": "#3d4560",
}

# Curve colors for pyqtgraph (high contrast in both Light and Dark themes)
PLOT_COLORS = {
    "U": "#2563eb",      # Blue
    "V": "#16a34a",      # Green
    "W": "#d97706",      # Amber
    "TOTAL": "#dc2626",  # Red
    "BUS": "#7c3aed",    # Violet
}


def build_qss(t: dict[str, str]) -> str:
    return f"""
QMainWindow, QDialog {{
    background-color: {t['bg']};
    color: {t['on_surface']};
    font-family: {FONT_BODY};
    font-size: {TYPO_BODY_MD[0]}px;
}}

QWidget {{
    color: {t['on_surface']};
    font-family: {FONT_BODY};
    font-size: {TYPO_BODY_MD[0]}px;
}}

QFrame[class="card"] {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_LG}px;
}}

QFrame[class="topBar"] {{
    background-color: {t['surface']};
    border-bottom: 1px solid {t['outline_variant']};
}}

QLabel[class="headline-md"] {{
    font-family: {FONT_HEADING};
    font-size: {TYPO_HEADLINE_MD[0]}px;
    font-weight: {TYPO_HEADLINE_MD[1]};
    color: {t['on_surface']};
}}

QLabel[class="headline-sm"] {{
    font-family: {FONT_HEADING};
    font-size: {TYPO_HEADLINE_SM[0]}px;
    font-weight: {TYPO_HEADLINE_SM[1]};
    color: {t['on_surface']};
}}

QLabel[class="label-md"] {{
    font-size: {TYPO_LABEL_MD[0]}px;
    font-weight: {TYPO_LABEL_MD[1]};
    color: {t['on_surface_variant']};
}}

QLabel[class="muted"] {{
    color: {t['on_surface_variant']};
    font-size: {TYPO_BODY_SM[0]}px;
}}

QLabel[class="mono"] {{
    font-family: {FONT_MONO};
    font-size: {TYPO_BODY_MD[0]}px;
    font-weight: 600;
}}

QLabel[status="success"] {{
    background-color: {t['success_bg']};
    color: {t['success']};
    border-radius: {RADIUS_FULL}px;
    padding: 4px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 700;
}}

QLabel[status="warning"] {{
    background-color: {t['warning_bg']};
    color: {t['warning']};
    border-radius: {RADIUS_FULL}px;
    padding: 4px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 700;
}}

QLabel[status="danger"] {{
    background-color: {t['error_bg']};
    color: {t['error']};
    border-radius: {RADIUS_FULL}px;
    padding: 4px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 700;
}}

QLabel[status="neutral"] {{
    background-color: {t['surface_low']};
    color: {t['on_surface_variant']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_FULL}px;
    padding: 4px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 600;
}}

QPushButton {{
    font-size: {TYPO_LABEL_MD[0]}px;
    font-weight: {TYPO_LABEL_MD[1]};
    padding: {SPACING_SM}px {SPACING_MD}px;
    border-radius: {RADIUS_DEFAULT}px;
    border: 1px solid {t['outline_variant']};
    background-color: {t['surface_lowest']};
    color: {t['on_surface']};
    min-height: 20px;
}}
QPushButton:hover {{
    background-color: {t['surface_low']};
    border-color: {t['outline']};
}}
QPushButton:pressed {{
    background-color: {t['surface_high']};
}}
QPushButton:focus {{
    border: 2px solid {t['primary']};
}}
QPushButton:disabled {{
    color: {t['outline']};
    background-color: {t['surface_low']};
    border-color: {t['outline_variant']};
}}

QPushButton[class="primary"] {{
    background-color: {t['primary']};
    color: {t['on_primary']};
    border: none;
}}
QPushButton[class="primary"]:hover {{
    background-color: {t['primary_hover']};
}}
QPushButton[class="primary"]:pressed {{
    background-color: {t['primary']};
}}
QPushButton[class="primary"]:disabled {{
    background-color: {t['outline_variant']};
    color: {t['on_surface_variant']};
}}

QPushButton[class="danger"] {{
    background-color: {t['error']};
    color: {t['on_error']};
    border: none;
    font-weight: 700;
}}
QPushButton[class="danger"]:hover {{
    background-color: {t['error_hover']};
}}
QPushButton[class="danger"]:pressed {{
    background-color: {t['error']};
}}

QPushButton[class="estop"] {{
    background-color: {t['error']};
    color: {t['on_error']};
    border: 2px solid {t['error_hover']};
    border-radius: {RADIUS_MD}px;
    font-size: 13px;
    font-weight: 800;
    padding: {SPACING_SM}px {SPACING_MD + 4}px;
}}
QPushButton[class="estop"]:hover {{
    background-color: {t['error_hover']};
}}

QPushButton[class="toggle-hi"]:checked {{
    background-color: {t['error']};
    color: {t['on_error']};
    border-color: {t['error']};
}}
QPushButton[class="toggle-lo"]:checked {{
    background-color: {t['primary']};
    color: {t['on_primary']};
    border-color: {t['primary']};
}}
QPushButton[class="toggle-off"]:checked {{
    background-color: {t['surface_high']};
    color: {t['on_surface']};
    border-color: {t['outline']};
}}

QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_SM}px;
    padding: 4px {SPACING_SM}px;
    color: {t['on_surface']};
}}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {{
    border: 2px solid {t['primary']};
}}
QLineEdit:disabled, QComboBox:disabled, QSpinBox:disabled {{
    background-color: {t['surface_low']};
    color: {t['outline']};
}}
QComboBox QAbstractItemView {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    selection-background-color: {t['primary_fixed']};
    selection-color: {t['on_surface']};
}}

QPlainTextEdit[class="console"] {{
    font-family: {FONT_MONO};
    font-size: 11px;
    background-color: {t['surface_low']};
}}

QTabWidget::pane {{
    border: 1px solid {t['outline_variant']};
    border-radius: 0 {RADIUS_LG}px {RADIUS_LG}px {RADIUS_LG}px;
    background-color: {t['bg']};
    top: -1px;
}}
QTabBar::tab {{
    padding: {SPACING_SM}px {SPACING_MD}px;
    font-size: {TYPO_LABEL_MD[0]}px;
    font-weight: 600;
    color: {t['on_surface_variant']};
    border-bottom: 2px solid transparent;
    background: transparent;
}}
QTabBar::tab:selected {{
    color: {t['primary']};
    border-bottom: 2px solid {t['primary']};
    background-color: {t['surface_lowest']};
}}
QTabBar::tab:hover:!selected {{
    color: {t['on_surface']};
    background-color: {t['surface_low']};
}}

QTableWidget {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_LG}px;
    alternate-background-color: {t['surface_low']};
    gridline-color: {t['outline_variant']};
    font-size: {TYPO_BODY_SM[0]}px;
}}
QHeaderView::section {{
    background-color: {t['surface_low']};
    color: {t['on_surface_variant']};
    font-size: {TYPO_LABEL_MD[0]}px;
    font-weight: 700;
    padding: {SPACING_XS}px {SPACING_SM}px;
    border: none;
    border-right: 1px solid {t['outline_variant']};
    border-bottom: 1px solid {t['outline_variant']};
}}

QSlider::groove:horizontal {{
    height: 6px;
    background: {t['surface_high']};
    border-radius: 3px;
}}
QSlider::handle:horizontal {{
    width: 16px;
    height: 16px;
    background: {t['primary']};
    border-radius: 8px;
    margin: -5px 0;
}}
QSlider::sub-page:horizontal {{
    background: {t['primary']};
    border-radius: 3px;
}}

QScrollBar:vertical {{
    width: 8px;
    background: transparent;
}}
QScrollBar::handle:vertical {{
    background: {t['outline_variant']};
    border-radius: 4px;
    min-height: 24px;
}}
QScrollBar::handle:vertical:hover {{
    background: {t['outline']};
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
    height: 0;
}}
"""


LIGHT_QSS = build_qss(LIGHT_TOKENS)
DARK_QSS = build_qss(DARK_TOKENS)


def repolish(widget: QWidget) -> None:
    style = widget.style()
    if style is not None:
        style.unpolish(widget)
        style.polish(widget)
    widget.update()


class ThemeManager(QObject):
    theme_changed = pyqtSignal(bool)  # is_dark

    def __init__(self, target: QWidget | QApplication) -> None:
        super().__init__()
        self._target = target
        self._dark = False

    @property
    def is_dark(self) -> bool:
        return self._dark

    @property
    def tokens(self) -> dict[str, str]:
        return DARK_TOKENS if self._dark else LIGHT_TOKENS

    def apply_light(self) -> None:
        self._dark = False
        self._target.setStyleSheet(LIGHT_QSS)
        self.theme_changed.emit(False)

    def apply_dark(self) -> None:
        self._dark = True
        self._target.setStyleSheet(DARK_QSS)
        self.theme_changed.emit(True)

    def toggle(self) -> None:
        if self._dark:
            self.apply_light()
        else:
            self.apply_dark()
