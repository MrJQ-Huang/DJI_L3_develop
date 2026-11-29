"""Wrapping action rows for the full application's narrow sensor pages."""
from PyQt5.QtCore import QRect, QSize, Qt
from PyQt5.QtWidgets import QLayout


class FlowLayout(QLayout):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.items = []
        self.setContentsMargins(0, 0, 0, 0)
        self.setSpacing(8)

    def addItem(self, item):
        self.items.append(item)

    def addWidget(self, widget, *args):
        super().addWidget(widget)

    def addStretch(self, *args):
        pass

    def count(self):
        return len(self.items)

    def itemAt(self, index):
        return self.items[index] if 0 <= index < len(self.items) else None

    def takeAt(self, index):
        return self.items.pop(index) if 0 <= index < len(self.items) else None

    def expandingDirections(self):
        return Qt.Orientations(0)

    def hasHeightForWidth(self):
        return True

    def heightForWidth(self, width):
        return self._layout(QRect(0, 0, width, 0), True)

    def setGeometry(self, rect):
        super().setGeometry(rect)
        self._layout(rect, False)

    def sizeHint(self):
        return self.minimumSize()

    def minimumSize(self):
        size = QSize()
        for item in self.items:
            if not item.isEmpty():
                size = size.expandedTo(item.minimumSize())
        return size

    def _layout(self, rect, dry):
        x, y, row_height = rect.x(), rect.y(), 0
        row = []

        def place_row():
            if not dry:
                for item, left, width, height in row:
                    item.setGeometry(QRect(left, y + (row_height - height) // 2, width, height))

        for item in self.items:
            if item.isEmpty():
                continue
            hint = item.sizeHint()
            width = min(hint.width(), max(1, rect.width()))
            height = item.heightForWidth(width) if item.hasHeightForWidth() else hint.height()
            height = max(item.minimumSize().height(), height)
            if x > rect.x() and x + width > rect.right() + 1:
                place_row()
                x, y, row_height = rect.x(), y + row_height + self.spacing(), 0
                row = []
            row.append((item, x, width, height))
            x += width + self.spacing()
            row_height = max(row_height, height)
        place_row()
        return y + row_height - rect.y()
