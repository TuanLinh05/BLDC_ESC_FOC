"""Crisp embedded SVG icon helpers rendered via PyQt6.QtSvg (DPI-independent)."""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

from PyQt6.QtCore import QByteArray, Qt
from PyQt6.QtGui import QIcon, QPainter, QPixmap
from PyQt6.QtSvg import QSvgRenderer

_SVG_PATHS: dict[str, str] = {
    "motor": (
        '<circle cx="12" cy="12" r="9"/>'
        '<circle cx="12" cy="12" r="3"/>'
        '<path d="M12 3v3M12 18v3M3 12h3M18 12h3"/>'
    ),
    "plug": (
        '<path d="M12 22v-5"/>'
        '<path d="M9 8V2M15 8V2"/>'
        '<path d="M18 8v5a4 4 0 0 1-4 4h-4a4 4 0 0 1-4-4V8Z"/>'
    ),
    "refresh": (
        '<path d="M21 12a9 9 0 0 0-9-9 9.75 9.75 0 0 0-6.74 2.74L3 8"/>'
        '<path d="M3 3v5h5"/>'
        '<path d="M3 12a9 9 0 0 0 9 9 9.75 9.75 0 0 0 6.74-2.74L21 16"/>'
        '<path d="M16 16h5v5"/>'
    ),
    "calib": (
        '<path d="M12 3v3M12 18v3M4.93 4.93l2.12 2.12M16.95 16.95l2.12 2.12'
        'M3 12h3M18 12h3M4.93 19.07l2.12-2.12M16.95 7.05l2.12-2.12"/>'
        '<circle cx="12" cy="12" r="4"/>'
    ),
    "play": '<polygon points="6 3 20 12 6 21 6 3"/>',
    "stop": '<rect x="5" y="5" width="14" height="14" rx="2"/>',
    "alert": (
        '<polygon points="7.86 2 16.14 2 22 7.86 22 16.14 16.14 22 7.86 22 2 16.14 2 7.86 7.86 2"/>'
        '<line x1="12" y1="8" x2="12" y2="12"/>'
        '<line x1="12" y1="16" x2="12.01" y2="16"/>'
    ),
    "pause": (
        '<rect x="6" y="4" width="4" height="16" rx="1"/>'
        '<rect x="14" y="4" width="4" height="16" rx="1"/>'
    ),
    "clear": (
        '<path d="M3 6h18"/>'
        '<path d="M8 6V4a1 1 0 0 1 1-1h6a1 1 0 0 1 1 1v2"/>'
        '<path d="M19 6l-1 14a2 2 0 0 1-2 2H8a2 2 0 0 1-2-2L5 6"/>'
    ),
    "check": '<polyline points="20 6 9 17 4 12"/>',
    "activity": '<polyline points="22 12 18 12 15 21 9 3 6 12 2 12"/>',
    "wave": (
        '<path d="M2 12c2-6 4-6 6 0s4 6 6 0 4-6 6 0"/>'
    ),
}


@lru_cache(maxsize=128)
def svg_pixmap(name: str, color: str, size: int = 16) -> QPixmap:
    """Render an inline Lucide-style SVG icon into a crisp QPixmap."""
    body = _SVG_PATHS.get(name, _SVG_PATHS["activity"])
    svg = (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{size}" height="{size}" '
        f'viewBox="0 0 24 24" fill="none" stroke="{color}" '
        f'stroke-width="2" stroke-linecap="round" stroke-linejoin="round">'
        f"{body}</svg>"
    )
    pix = QPixmap(size, size)
    pix.fill(Qt.GlobalColor.transparent)
    renderer = QSvgRenderer(QByteArray(svg.encode("utf-8")))
    painter = QPainter(pix)
    renderer.render(painter)
    painter.end()
    return pix


def svg_icon(name: str, color: str, size: int = 16) -> QIcon:
    """Return a QIcon rendered from an inline SVG vector path."""
    return QIcon(svg_pixmap(name, color, size))


_ASSETS_DIR = Path(__file__).resolve().parent / "assets"


def asset_url(filename: str) -> str:
    """Return a forward-slash filesystem path suitable for Qt QSS url(...)."""
    return (_ASSETS_DIR / filename).resolve().as_posix()
