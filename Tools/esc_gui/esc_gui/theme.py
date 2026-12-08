"""Light-only Modern Enterprise Design Tokens and QSS for the BLDC ESC Demo GUI."""
from __future__ import annotations

from PyQt6.QtWidgets import QLabel, QWidget

from esc_gui.icons import asset_url

# Spacing (4px base grid)
SPACING_UNIT = 4
SPACING_XS = 4
SPACING_SM = 8
SPACING_MD = 16
SPACING_LG = 24
SPACING_XL = 32

# Border Radius
RADIUS_SM = 4
RADIUS_DEFAULT = 6
RADIUS_LG = 8
RADIUS_FULL = 9999

# Typography (verified available on Windows; tabular monospace for live readouts)
FONT_HEADING = "'Segoe UI', sans-serif"
FONT_BODY = "'Segoe UI', sans-serif"
FONT_MONO = "'Cascadia Code', 'Consolas', monospace"

TYPO_HEADLINE_LG = (22, 700)
TYPO_HEADLINE_MD = (16, 700)
TYPO_HEADLINE_SM = (14, 600)
TYPO_BODY_MD = (13, 400)
TYPO_BODY_SM = (12, 400)
TYPO_LABEL_MD = (12, 600)
TYPO_LABEL_SM = (11, 600)

# Light Design Tokens (High-contrast Swiss/Enterprise Light Palette)
LIGHT_TOKENS: dict[str, str] = {
    "bg": "#EFF3F8",
    "surface_lowest": "#FFFFFF",
    "surface_low": "#F4F7FB",
    "surface": "#E6EEF8",
    "surface_high": "#DCE6F4",
    "on_surface": "#0F172A",
    "on_surface_variant": "#475569",
    "outline": "#94A3B8",
    "outline_variant": "#CBD5E1",
    "primary": "#0047B3",
    "primary_hover": "#00358A",
    "primary_pressed": "#002B70",
    "on_primary": "#FFFFFF",
    "primary_fixed": "#E6F0FF",
    "primary_border": "#B8D0FA",
    "success": "#157347",
    "success_bg": "#E6F7EE",
    "success_border": "#A7E3C3",
    "warning": "#B45309",
    "warning_bg": "#FEF3C7",
    "warning_border": "#FCD34D",
    "error": "#DC2626",
    "error_hover": "#B91C1C",
    "error_pressed": "#991B1B",
    "on_error": "#FFFFFF",
    "error_bg": "#FEE2E2",
    "error_border": "#FCA5A5",
    "plot_bg": "#FFFFFF",
    "plot_fg": "#0F172A",
    "plot_muted": "#475569",
    "plot_grid": "#CBD5E1",
}

# Distinct high-contrast curves on white card background (never crammed into one plot)
PLOT_COLORS: dict[str, str] = {
    "SPEED": "#0052CC",
    "TARGET": "#64748B",
    "ITOT": "#DC2626",
    "VBUS": "#6D28D9",
    "IQ": "#15803D",
    "IQ_REF": "#D97706",
    "DUTY": "#D97706",
    "PHASE_U": "#2563EB",
    "PHASE_V": "#15803D",
    "PHASE_W": "#D97706",
    "FFT": "#0047B3",
}


def build_light_qss(t: dict[str, str] = LIGHT_TOKENS) -> str:
    """Build complete Light QSS stylesheet strictly from design tokens."""
    chev_down = asset_url("chevron-down.svg")
    chev_up_sm = asset_url("chevron-up-sm.svg")
    chev_down_sm = asset_url("chevron-down-sm.svg")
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

QScrollArea {{
    background-color: {t['bg']};
    border: none;
}}
QScrollArea > QWidget > QWidget {{
    background-color: {t['bg']};
}}

QFrame[class="topBar"] {{
    background-color: {t['surface_lowest']};
    border-bottom: 1px solid {t['outline_variant']};
}}
QFrame[class="topBar"] QPushButton {{
    padding: 4px 10px;
}}

QFrame[class="card"] {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_LG}px;
}}

QFrame[class="kpiCard"] {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_LG}px;
}}

QFrame[class="subSurface"] {{
    background-color: {t['surface_low']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_DEFAULT}px;
}}

QFrame[class="divider"] {{
    background-color: {t['outline_variant']};
    max-height: 1px;
    border: none;
}}

QLabel[class="headline-lg"] {{
    font-family: {FONT_HEADING};
    font-size: {TYPO_HEADLINE_LG[0]}px;
    font-weight: {TYPO_HEADLINE_LG[1]};
    color: {t['on_surface']};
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
    color: {t['on_surface']};
}}

QLabel[class="kpiValue"] {{
    font-family: {FONT_MONO};
    font-size: 20px;
    font-weight: 700;
    color: {t['on_surface']};
}}

QLabel[status="success"] {{
    background-color: {t['success_bg']};
    color: {t['success']};
    border: 1px solid {t['success_border']};
    border-radius: {RADIUS_FULL}px;
    padding: 3px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 700;
}}

QLabel[status="warning"] {{
    background-color: {t['warning_bg']};
    color: {t['warning']};
    border: 1px solid {t['warning_border']};
    border-radius: {RADIUS_FULL}px;
    padding: 3px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 700;
}}

QLabel[status="danger"] {{
    background-color: {t['error_bg']};
    color: {t['error']};
    border: 1px solid {t['error_border']};
    border-radius: {RADIUS_FULL}px;
    padding: 3px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 700;
}}

QLabel[status="info"] {{
    background-color: {t['primary_fixed']};
    color: {t['primary']};
    border: 1px solid {t['primary_border']};
    border-radius: {RADIUS_FULL}px;
    padding: 3px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 700;
}}

QLabel[status="neutral"] {{
    background-color: {t['surface_low']};
    color: {t['on_surface_variant']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_FULL}px;
    padding: 3px {SPACING_SM + 4}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 600;
}}

QPushButton {{
    font-size: {TYPO_LABEL_MD[0]}px;
    font-weight: 600;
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
    border: 1px solid {t['primary']};
}}
QPushButton[class="primary"]:hover {{
    background-color: {t['primary_hover']};
    border-color: {t['primary_hover']};
}}
QPushButton[class="primary"]:pressed {{
    background-color: {t['primary_pressed']};
}}
QPushButton[class="primary"]:disabled {{
    background-color: {t['outline_variant']};
    border-color: {t['outline_variant']};
    color: {t['surface_lowest']};
}}

QPushButton[class="danger"] {{
    background-color: {t['surface_lowest']};
    color: {t['error']};
    border: 1px solid {t['error_border']};
    font-weight: 700;
}}
QPushButton[class="danger"]:hover {{
    background-color: {t['error_bg']};
    border-color: {t['error']};
}}
QPushButton[class="danger"]:pressed {{
    background-color: {t['error']};
    color: {t['on_error']};
}}
QPushButton[class="danger"]:disabled {{
    background-color: {t['surface_low']};
    color: {t['outline']};
    border-color: {t['outline_variant']};
}}

QPushButton[class="estop"] {{
    background-color: {t['error']};
    color: {t['on_error']};
    border: 2px solid {t['error_hover']};
    border-radius: {RADIUS_DEFAULT}px;
    font-size: 13px;
    font-weight: 800;
    padding: {SPACING_SM}px {SPACING_MD}px;
}}
QPushButton[class="estop"]:hover {{
    background-color: {t['error_hover']};
}}
QPushButton[class="estop"]:pressed {{
    background-color: {t['error_pressed']};
}}

QPushButton[class="segment"] {{
    background-color: {t['surface_low']};
    color: {t['on_surface_variant']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_DEFAULT}px;
    padding: {SPACING_SM}px {SPACING_SM + 4}px;
    font-weight: 600;
}}
QPushButton[class="segment"]:hover {{
    background-color: {t['surface_high']};
    color: {t['on_surface']};
}}
QPushButton[class="segment"]:checked {{
    background-color: {t['primary_fixed']};
    color: {t['primary']};
    border: 1px solid {t['primary']};
    font-weight: 700;
}}

QPushButton[class="chip"] {{
    background-color: {t['surface_low']};
    color: {t['on_surface_variant']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_FULL}px;
    padding: 4px {SPACING_SM + 4}px;
    font-size: {TYPO_BODY_SM[0]}px;
    font-weight: 600;
}}
QPushButton[class="chip"]:hover {{
    background-color: {t['primary_fixed']};
    color: {t['primary']};
    border-color: {t['primary_border']};
}}
QPushButton[class="chip"]:pressed {{
    background-color: {t['surface_high']};
}}

QPushButton[class="compactToggle"] {{
    background-color: {t['surface_low']};
    color: {t['on_surface_variant']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_SM}px;
    padding: 2px {SPACING_SM}px;
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 600;
    min-height: 18px;
}}
QPushButton[class="compactToggle"]:hover {{
    background-color: {t['surface_high']};
    color: {t['on_surface']};
}}

QComboBox, QSpinBox, QDoubleSpinBox {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_SM}px;
    padding: 4px 26px 4px 10px;
    color: {t['on_surface']};
    min-height: 22px;
}}
QComboBox::drop-down {{
    subcontrol-origin: padding;
    subcontrol-position: top right;
    width: 24px;
    border: none;
    background: transparent;
}}
QComboBox::down-arrow {{
    image: url({chev_down});
    width: 12px;
    height: 12px;
}}
QSpinBox::up-button, QDoubleSpinBox::up-button {{
    subcontrol-origin: border;
    subcontrol-position: top right;
    width: 20px;
    border: none;
    border-left: 1px solid {t['outline_variant']};
    border-bottom: 1px solid {t['outline_variant']};
    border-top-right-radius: {RADIUS_SM}px;
    background-color: {t['surface_low']};
}}
QSpinBox::down-button, QDoubleSpinBox::down-button {{
    subcontrol-origin: border;
    subcontrol-position: bottom right;
    width: 20px;
    border: none;
    border-left: 1px solid {t['outline_variant']};
    border-bottom-right-radius: {RADIUS_SM}px;
    background-color: {t['surface_low']};
}}
QSpinBox::up-button:hover, QDoubleSpinBox::up-button:hover,
QSpinBox::down-button:hover, QDoubleSpinBox::down-button:hover {{
    background-color: {t['surface_high']};
}}
QSpinBox::up-arrow, QDoubleSpinBox::up-arrow {{
    image: url({chev_up_sm});
    width: 10px;
    height: 10px;
}}
QSpinBox::down-arrow, QDoubleSpinBox::down-arrow {{
    image: url({chev_down_sm});
    width: 10px;
    height: 10px;
}}
QComboBox:hover, QSpinBox:hover, QDoubleSpinBox:hover {{
    border-color: {t['outline']};
}}
QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {{
    border: 2px solid {t['primary']};
}}
QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {{
    background-color: {t['surface_low']};
    color: {t['outline']};
}}
QComboBox QAbstractItemView {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_DEFAULT}px;
    padding: {SPACING_XS}px;
    selection-background-color: {t['primary_fixed']};
    selection-color: {t['primary']};
    outline: none;
}}

QSlider::groove:horizontal {{
    height: 6px;
    background: {t['surface_high']};
    border-radius: 3px;
}}
QSlider::handle:horizontal {{
    width: 18px;
    height: 18px;
    background: {t['primary']};
    border: 2px solid {t['surface_lowest']};
    border-radius: 9px;
    margin: -6px 0;
}}
QSlider::handle:horizontal:hover {{
    background: {t['primary_hover']};
}}
QSlider::sub-page:horizontal {{
    background: {t['primary']};
    border-radius: 3px;
}}
QSlider::handle:horizontal:disabled {{
    background: {t['outline']};
}}
QSlider::sub-page:horizontal:disabled {{
    background: {t['outline_variant']};
}}

QProgressBar {{
    background-color: {t['surface_high']};
    border: none;
    border-radius: 3px;
    height: 6px;
    text-align: center;
    font-size: 0px;
}}
QProgressBar::chunk {{
    background-color: {t['primary']};
    border-radius: 3px;
}}

QTabWidget {{
    background-color: {t['bg']};
}}
QTabWidget::pane {{
    border: none;
    background-color: {t['bg']};
}}
QTabWidget QStackedWidget {{
    background-color: {t['bg']};
}}
QTabBar::tab {{
    padding: 6px 12px;
    font-size: {TYPO_LABEL_MD[0]}px;
    font-weight: 600;
    color: {t['on_surface_variant']};
    border: 1px solid transparent;
    border-bottom: 2px solid transparent;
    background: transparent;
    margin-right: {SPACING_XS}px;
}}
QTabBar::tab:selected {{
    color: {t['primary']};
    border-bottom: 2px solid {t['primary']};
    background-color: {t['surface_lowest']};
    border-top-left-radius: {RADIUS_DEFAULT}px;
    border-top-right-radius: {RADIUS_DEFAULT}px;
}}
QTabBar::tab:hover:!selected {{
    color: {t['on_surface']};
    background-color: {t['surface_low']};
    border-top-left-radius: {RADIUS_DEFAULT}px;
    border-top-right-radius: {RADIUS_DEFAULT}px;
}}

QTableWidget {{
    background-color: {t['surface_lowest']};
    border: 1px solid {t['outline_variant']};
    border-radius: {RADIUS_DEFAULT}px;
    alternate-background-color: {t['surface_low']};
    gridline-color: {t['outline_variant']};
    font-size: {TYPO_BODY_SM[0]}px;
    outline: none;
}}
QTableWidget::item {{
    padding: 0 {SPACING_SM + 4}px;
}}
QHeaderView::section {{
    background-color: {t['surface_low']};
    color: {t['on_surface_variant']};
    font-size: {TYPO_LABEL_SM[0]}px;
    font-weight: 700;
    padding: {SPACING_XS}px {SPACING_SM + 4}px;
    border: none;
    border-right: 1px solid {t['outline_variant']};
    border-bottom: 1px solid {t['outline_variant']};
}}
QHeaderView::section:last {{
    border-right: none;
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


LIGHT_QSS = build_light_qss(LIGHT_TOKENS)


def repolish(widget: QWidget) -> None:
    """Force QSS re-evaluation after updating a dynamic property."""
    style = widget.style()
    if style is not None:
        style.unpolish(widget)
        style.polish(widget)
    widget.update()


def set_status_badge(label: QLabel, text: str, status: str) -> None:
    """Update a pill badge text and dynamic 'status' QSS property safely."""
    label.setText(text)
    if label.property("status") != status:
        label.setProperty("status", status)
        repolish(label)
