"""Explicit selection controls: mouse-wheel input never changes a value."""
from PyQt5.QtCore import QEvent,Qt
from PyQt5.QtWidgets import QComboBox,QDoubleSpinBox,QAbstractSpinBox


class ClickComboBox(QComboBox):
    def __init__(self,parent=None):
        super().__init__(parent)
        self.setFocusPolicy(Qt.StrongFocus)
        self.view().viewport().installEventFilter(self)

    def wheelEvent(self,event):
        event.ignore()  # A surrounding scroll area can scroll instead.

    def eventFilter(self,watched,event):
        if watched is self.view().viewport() and event.type()==QEvent.Wheel:
            event.ignore()
            return True
        return super().eventFilter(watched,event)


class ClickDoubleSpinBox(QDoubleSpinBox):
    def __init__(self,parent=None):
        super().__init__(parent)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setButtonSymbols(QAbstractSpinBox.UpDownArrows)

    def wheelEvent(self,event):
        event.ignore()
