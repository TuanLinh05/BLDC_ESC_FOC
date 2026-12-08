"""Gallery Light + Architectural Stone tokens and QSS following gemini-frontend-design."""
from __future__ import annotations

from PyQt6.QtWidgets import QLabel, QWidget

from esc_gui.icons import asset_url

SPACING_XS = 4
SPACING_SM = 8
SPACING_MD = 16
SPACING_LG = 24

RADIUS_SM = 4
RADIUS_DEFAULT = 6
RADIUS_LG = 8

# Strictly <= 2 font families and >= 13px body scale (3 body steps + exempt masthead/KPI)
FONT_SANS = "'Segoe UI', sans-serif"
FONT_MONO = "'Cascadia Code', 'Consolas', monospace"

TEXT_HEADING = (15, 600)
TEXT_BODY = (14, 400)
TEXT_SM = (13, 400)

TOKENS: dict[str, str] = {
    "canvas": "#EAECEF",
    "rail": "#F4F6F9",
    "panel": "#FFFFFF",
    "table_header": "#F1F4F8",
    "table_alt": "#F7F9FC",
    "track": "#E2E6ED",
    "surface_hover": "#F1F4F8",
    "ink": "#111827",
    "muted": "#4B5563",
    "border": "#CBD2DC",
    "border_strong": "#B2BCCB",
    "accent": "#1D4ED8",
    "accent_hover": "#1E40AF",
    "accent_soft": "#EFF6FF",
    "accent_border": "#BFDBFE",
    "on_accent": "#FFFFFF",
    "success": "#0F766E",
    "success_bg": "#F0FDFA",
    "success_border": "#99F6E4",
    "warning": "#B45309",
    "warning_bg": "#FFFBEB",
    "warning_border": "#FDE68A",
    "danger": "#DC2626",
    "danger_hover": "#B91C1C",
    "danger_bg": "#FEF2F2",
    "danger_border": "#FECACA",
    "plot_bg": "#FFFFFF",
    "plot_fg": "#111827",
    "plot_muted": "#4B5563",
    "plot_grid": "#DCE2EB",
}

PLOT_COLORS: dict[str, str] = {
    "SPEED": "#1D4ED8",
    "TARGET": "#6B7280",
    "ITOT": "#B91C1C",
    "VBUS": "#0F766E",
    "IQ": "#C2410C",
    "IQ_REF": "#6B7280",
    "DUTY": "#C2410C",
    "PHASE_U": "#1D4ED8",
    "PHASE_V": "#0F766E",
    "PHASE_W": "#C2410C",
    "FFT": "#1D4ED8",
}


def build_gemini_qss(t: dict[str, str] = TOKENS) -> str:
    chev_down = asset_url("chevron-down.svg")
    chev_up_sm = asset_url("chevron-up-sm.svg")
    chev_down_sm = asset_url("chevron-down-sm.svg")
    return f"""
QMainWindow, QDialog {{
    background-color: {t['canvas']};
    color: {t['ink']};
    font-family: {FONT_SANS};
    font-size: {TEXT_BODY[0]}px;
}}

QWidget {{
    color: {t['ink']};
    font-family: {FONT_SANS};
    font-size: {TEXT_BODY[0]}px;
}}

QFrame[role="topBar"] {{
    background-color: {t['panel']};
    border-bottom: 1px solid {t['border_strong']};
}}
QFrame[role="topBar"] QPushButton {{
    padding: 4px 10px;
}}

QFrame[role="railShell"] {{
    background-color: {t['rail']};
    border-right: 1px solid {t['border_strong']};
}}

QFrame[role="railZone"] {{
    background-color: {t['panel']};
    border: 1px solid {t['border']};
    border-radius: {RADIUS_DEFAULT}px;
}}

QFrame[role="kpiBar"] {{
    background-color: {t['panel']};
    border: 1px solid {t['border']};
    border-radius: {RADIUS_DEFAULT}px;
}}

QFrame[role="tableCard"] {{
    background-color: {t['panel']};
    border: 1px solid {t['border']};
    border-radius: {RADIUS_DEFAULT}px;
}}

QFrame[role="hairline"] {{
    background-color: {t['border']};
    max-height: 1px;
    border: none;
}}

QFrame[role="vHairline"] {{
    background-color: {t['border']};
    max-width: 1px;
    border: none;
}}

QFrame[role="plotFrame"] {{
    background-color: {t['panel']};
    border: 1px solid {t['border']};
    border-radius: {RADIUS_DEFAULT}px;
}}

QFrame[role="segmentedTrack"] {{
    background-color: {t['track']};
    border: 1px solid {t['border']};
    border-radius: {RADIUS_DEFAULT}px;
}}

QPushButton[role="segItem"] {{
    background-color: transparent;
    border: 1px solid transparent;
    border-radius: {RADIUS_SM}px;
    color: {t['muted']};
    font-size: {TEXT_SM[0]}px;
    font-weight: 500;
    padding: 4px {SPACING_SM}px;
}}
QPushButton[role="segItem"]:hover {{
    color: {t['ink']};
}}
QPushButton[role="segItem"]:checked {{
    background-color: {t['panel']};
    border: 1px solid {t['border_strong']};
    color: {t['ink']};
    font-weight: 600;
}}

QLabel[role="masthead"] {{
    font-size: 17px;
    font-weight: 700;
    color: {t['ink']};
}}

QLabel[role="heading"] {{
    font-size: {TEXT_HEADING[0]}px;
    font-weight: {TEXT_HEADING[1]};
    color: {t['ink']};
}}

QLabel[role="kpiNum"] {{
    font-family: {FONT_MONO};
    font-size: 22px;
    font-weight: 700;
    color: {t['ink']};
}}

QLabel[role="muted"] {{
    font-size: {TEXT_SM[0]}px;
    color: {t['muted']};
}}

QLabel[role="label"] {{
    font-size: {TEXT_SM[0]}px;
    font-weight: 600;
    color: {t['ink']};
}}

QLabel[role="mono"] {{
    font-family: {FONT_MONO};
    font-size: {TEXT_SM[0]}px;
    font-weight: 600;
    color: {t['ink']};
}}

QLabel[status="success"] {{
    color: {t['success']};
    background-color: {t['success_bg']};
    border: 1px solid {t['success_border']};
    border-radius: {RADIUS_SM}px;
    padding: 3px {SPACING_SM}px;
    font-size: {TEXT_SM[0]}px;
    font-weight: 600;
}}
QLabel[status="warning"] {{
    color: {t['warning']};
    background-color: {t['warning_bg']};
    border: 1px solid {t['warning_border']};
    border-radius: {RADIUS_SM}px;
    padding: 3px {SPACING_SM}px;
    font-size: {TEXT_SM[0]}px;
    font-weight: 600;
}}
QLabel[status="danger"] {{
    color: {t['danger']};
    background-color: {t['danger_bg']};
    border: 1px solid {t['danger_border']};
    border-radius: {RADIUS_SM}px;
    padding: 3px {SPACING_SM}px;
    font-size: {TEXT_SM[0]}px;
    font-weight: 600;
}}
QLabel[status="info"] {{
    color: {t['accent']};
    background-color: {t['accent_soft']};
    border: 1px solid {t['accent_border']};
    border-radius: {RADIUS_SM}px;
    padding: 3px {SPACING_SM}px;
    font-size: {TEXT_SM[0]}px;
    font-weight: 600;
}}
QLabel[status="neutral"] {{
    color: {t['muted']};
    background-color: {t['panel']};
    border: 1px solid {t['border']};
    border-radius: {RADIUS_SM}px;
    padding: 3px {SPACING_SM}px;
    font-size: {TEXT_SM[0]}px;
    font-weight: 500;
}}

QPushButton {{
    font-size: {TEXT_SM[0]}px;
    font-weight: 600;
    padding: 5px {SPACING_MD}px;
    border-radius: {RADIUS_DEFAULT}px;
    border: 1px solid {t['border_strong']};
    background-color: {t['panel']};
    color: {t['ink']};
}}
QPushButton:hover {{
    background-color: {t['surface_hover']};
}}
QPushButton:pressed {{
    background-color: {t['track']};
}}
QPushButton:disabled {{
    color: #9CA3AF;
    background-color: {t['rail']};
    border-color: {t['border']};
}}

QPushButton[role="compactToggle"] {{
    background-color: {t['rail']};
    color: {t['muted']};
    border: 1px solid {t['border']};
    border-radius: {RADIUS_SM}px;
    padding: 2px {SPACING_SM}px;
    font-size: 11px;
    font-weight: 600;
}}
QPushButton[role="compactToggle"]:hover {{
    background-color: {t['track']};
    color: {t['ink']};
}}

QPushButton[role="primary"] {{
    background-color: {t['accent']};
    color: {t['on_accent']};
    border: 1px solid {t['accent']};
}}
QPushButton[role="primary"]:hover {{
    background-color: {t['accent_hover']};
    border-color: {t['accent_hover']};
}}
QPushButton[role="primary"]:disabled {{
    background-color: {t['border_strong']};
    border-color: {t['border_strong']};
    color: {t['panel']};
}}

QPushButton[role="ghostDanger"] {{
    background-color: {t['panel']};
    color: {t['danger']};
    border: 1px solid #FECACA;
}}
QPushButton[role="ghostDanger"]:hover {{
    background-color: {t['danger_bg']};
    border-color: {t['danger']};
}}
QPushButton[role="ghostDanger"]:disabled {{
    color: #9CA3AF;
    border-color: {t['border']};
}}

QPushButton[role="estop"] {{
    background-color: {t['danger']};
    color: #FFFFFF;
    border: 1px solid {t['danger_hover']};
    border-radius: {RADIUS_DEFAULT}px;
    font-size: {TEXT_SM[0]}px;
    font-weight: 700;
    padding: 6px {SPACING_MD}px;
}}
QPushButton[role="estop"]:hover {{
    background-color: {t['danger_hover']};
}}

QComboBox, QSpinBox, QDoubleSpinBox {{
    background-color: {t['panel']};
    border: 1px solid {t['border_strong']};
    border-radius: {RADIUS_SM}px;
    padding: 4px 26px 4px 10px;
    color: {t['ink']};
    font-size: {TEXT_SM[0]}px;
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
QComboBox QAbstractItemView {{
    background-color: {t['panel']};
    border: 1px solid {t['border_strong']};
    border-radius: {RADIUS_DEFAULT}px;
    padding: {SPACING_XS}px;
    selection-background-color: {t['accent_soft']};
    selection-color: {t['accent']};
    outline: none;
}}
QSpinBox::up-button, QDoubleSpinBox::up-button {{
    subcontrol-origin: border;
    subcontrol-position: top right;
    width: 20px;
    border: none;
    border-left: 1px solid {t['border']};
    border-bottom: 1px solid {t['border']};
    border-top-right-radius: {RADIUS_SM}px;
    background-color: {t['rail']};
}}
QSpinBox::down-button, QDoubleSpinBox::down-button {{
    subcontrol-origin: border;
    subcontrol-position: bottom right;
    width: 20px;
    border: none;
    border-left: 1px solid {t['border']};
    border-bottom-right-radius: {RADIUS_SM}px;
    background-color: {t['rail']};
}}
QSpinBox::up-button:hover, QDoubleSpinBox::up-button:hover,
QSpinBox::down-button:hover, QDoubleSpinBox::down-button:hover {{
    background-color: {t['track']};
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
QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {{
    border: 1px solid {t['accent']};
}}

QSlider::groove:horizontal {{
    height: 4px;
    background: {t['track']};
    border-radius: 2px;
}}
QSlider::handle:horizontal {{
    width: 16px;
    height: 16px;
    background: {t['ink']};
    border: 2px solid {t['panel']};
    border-radius: 8px;
    margin: -6px 0;
}}
QSlider::handle:horizontal:hover {{
    background: {t['accent']};
}}
QSlider::sub-page:horizontal {{
    background: {t['accent']};
    border-radius: 2px;
}}

QProgressBar {{
    background-color: {t['track']};
    border: none;
    border-radius: 2px;
    height: 4px;
}}
QProgressBar::chunk {{
    background-color: {t['accent']};
    border-radius: 2px;
}}

QTabWidget {{
    background-color: {t['canvas']};
}}
QTabWidget::pane {{
    border: none;
    background-color: {t['canvas']};
}}
QTabWidget QStackedWidget {{
    background-color: {t['canvas']};
}}
QTabBar::tab {{
    padding: 6px 12px;
    font-size: {TEXT_SM[0]}px;
    font-weight: 500;
    color: {t['muted']};
    border: 1px solid transparent;
    border-bottom: 2px solid transparent;
    background: transparent;
    margin-right: {SPACING_XS}px;
}}
QTabBar::tab:selected {{
    color: {t['ink']};
    font-weight: 600;
    background-color: {t['panel']};
    border: 1px solid {t['border']};
    border-bottom: 2px solid {t['accent']};
    border-top-left-radius: {RADIUS_DEFAULT}px;
    border-top-right-radius: {RADIUS_DEFAULT}px;
}}
QTabBar::tab:hover:!selected {{
    color: {t['ink']};
    background-color: {t['rail']};
    border-top-left-radius: {RADIUS_DEFAULT}px;
    border-top-right-radius: {RADIUS_DEFAULT}px;
}}

QTableWidget {{
    background-color: {t['panel']};
    alternate-background-color: {t['table_alt']};
    border: 1px solid {t['border']};
    border-radius: {RADIUS_SM}px;
    gridline-color: {t['plot_grid']};
    font-size: {TEXT_SM[0]}px;
    outline: none;
}}
QTableWidget::item {{
    padding: 0 {SPACING_SM + 4}px;
}}
QHeaderView::section {{
    background-color: {t['table_header']};
    color: {t['ink']};
    font-size: 12px;
    font-weight: 700;
    padding: 6px {SPACING_SM + 4}px;
    border: none;
    border-right: 1px solid {t['border']};
    border-bottom: 1px solid {t['border_strong']};
}}
QHeaderView::section:last {{
    border-right: none;
}}

QScrollBar:vertical {{
    width: 6px;
    background: transparent;
}}
QScrollBar::handle:vertical {{
    background: {t['border_strong']};
    border-radius: 3px;
    min-height: 24px;
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{
    height: 0;
}}
"""


GEMINI_LIGHT_QSS = build_gemini_qss(TOKENS)


def repolish(widget: QWidget) -> None:
    style = widget.style()
    if style is not None:
        style.unpolish(widget)
        style.polish(widget)
    widget.update()


def set_status_badge(label: QLabel, text: str, status: str) -> None:
    label.setText(text)
    if label.property("status") != status:
        label.setProperty("status", status)
        repolish(label)
