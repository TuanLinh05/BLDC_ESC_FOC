"""Connected SegmentedToggle control (replaces separate bordered button clusters)."""
from __future__ import annotations

from typing import Any, Optional

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import QButtonGroup, QFrame, QHBoxLayout, QPushButton, QWidget


class SegmentedToggle(QFrame):
    """Unified segmented pill track with seamlessly joined mutually-exclusive options."""

    selection_changed = pyqtSignal(object)

    def __init__(
        self,
        options: list[tuple[str, Any]],
        height: int = 34,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setProperty("role", "segmentedTrack")
        self.setFixedHeight(height)

        self._layout = QHBoxLayout(self)
        self._layout.setContentsMargins(3, 3, 3, 3)
        self._layout.setSpacing(2)

        self._group = QButtonGroup(self)
        self._buttons: dict[Any, QPushButton] = {}
        self._ordered_keys: list[Any] = []
        self._current_key: Any = None

        self.set_options(options)

    def set_options(self, options: list[tuple[str, Any]], select_key: Any = None) -> None:
        for btn in self._buttons.values():
            self._group.removeButton(btn)
            self._layout.removeWidget(btn)
            btn.hide()
            btn.setParent(None)
            btn.deleteLater()
        self._buttons.clear()
        self._ordered_keys.clear()

        for idx, (label, key) in enumerate(options):
            btn = QPushButton(label)
            btn.setProperty("role", "segItem")
            btn.setCheckable(True)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.clicked.connect(lambda _=False, k=key: self._on_btn_clicked(k))
            self._group.addButton(btn)
            self._layout.addWidget(btn, 1)
            self._buttons[key] = btn
            self._ordered_keys.append(key)
            if idx == 0 and select_key is None:
                select_key = key

        if select_key is not None and select_key in self._buttons:
            self._apply_selection(select_key)

    def select(self, key: Any, emit: bool = True) -> None:
        if key not in self._buttons:
            return
        changed = key != self._current_key
        self._apply_selection(key)
        if emit and changed:
            self.selection_changed.emit(key)

    def sync_to_value(self, key: Any) -> None:
        """Highlight matching segment without emitting, or clear highlight if custom value."""
        self._apply_selection(key if key in self._buttons else None)

    @property
    def current_key(self) -> Any:
        return self._current_key

    def _apply_selection(self, key: Any) -> None:
        self._current_key = key
        for k, btn in self._buttons.items():
            btn.setChecked(k == key)

    def _on_btn_clicked(self, key: Any) -> None:
        if key != self._current_key:
            self._apply_selection(key)
            self.selection_changed.emit(key)
