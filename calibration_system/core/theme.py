"""Visual theme for the desktop calibration workstation."""

APP_STYLESHEET = """
QWidget {
    background: #ffffff;
    color: #172033;
    font-family: "Noto Sans CJK SC", "Microsoft YaHei", sans-serif;
    font-size: 13px;
}
QMainWindow, QWidget#appShell, QStackedWidget#pageStack {
    background: #f5f7fa;
}
QWidget#sidebar {
    background: #ffffff;
    border-right: 1px solid #dfe4ea;
}
QLabel#brandTitle {
    color: #10233f;
    font-size: 22px;
    font-weight: 700;
}
QLabel#brandSubtitle, QLabel#pageSubtitle, QLabel#mutedText {
    color: #667085;
}
QLabel#pageTitle {
    color: #101828;
    font-size: 22px;
    font-weight: 700;
}
QLabel#sectionTitle {
    color: #101828;
    font-size: 16px;
    font-weight: 600;
}
QLabel#statusBadge {
    background: #ecfdf3;
    color: #027a48;
    border: 1px solid #abefc6;
    border-radius: 8px;
    padding: 5px 10px;
}
QPushButton {
    background: #ffffff;
    border: 1px solid #cfd6df;
    border-radius: 6px;
    padding: 7px 12px;
    min-height: 20px;
}
QPushButton:hover {
    background: #f7f9fc;
    border-color: #98a2b3;
}
QPushButton:pressed {
    background: #eef2f6;
}
QPushButton:disabled {
    color: #98a2b3;
    background: #f2f4f7;
    border-color: #e4e7ec;
}
QPushButton#navButton {
    border: 0;
    border-radius: 6px;
    padding: 11px 12px;
    text-align: left;
    color: #475467;
    font-weight: 500;
}
QPushButton#navButton:hover {
    background: #f2f4f7;
}
QPushButton#navButton:checked {
    background: #eaf2ff;
    color: #175cd3;
    font-weight: 600;
}
QPushButton#primaryButton {
    background: #175cd3;
    color: #ffffff;
    border-color: #175cd3;
    font-weight: 600;
}
QPushButton#primaryButton:hover {
    background: #1849a9;
}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit {
    background: #ffffff;
    border: 1px solid #cfd6df;
    border-radius: 5px;
    padding: 5px 7px;
    selection-background-color: #b2ccff;
}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus,
QPlainTextEdit:focus {
    border-color: #2e90fa;
}
QTableWidget {
    background: #ffffff;
    alternate-background-color: #f8fafc;
    border: 1px solid #dfe4ea;
    border-radius: 6px;
    gridline-color: #eaecf0;
}
QHeaderView::section {
    background: #f2f4f7;
    color: #344054;
    border: 0;
    border-right: 1px solid #e4e7ec;
    border-bottom: 1px solid #d0d5dd;
    padding: 7px;
    font-weight: 600;
}
QTableWidget::item:selected {
    background: #dbeafe;
    color: #10233f;
}
QCheckBox {
    spacing: 7px;
}
QSlider::groove:horizontal {
    height: 5px;
    background: #d0d5dd;
    border-radius: 2px;
}
QSlider::handle:horizontal {
    background: #175cd3;
    width: 16px;
    margin: -6px 0;
    border-radius: 8px;
}
QToolTip {
    background: #101828;
    color: #ffffff;
    border: 0;
    padding: 5px;
}
"""


def apply_theme(application):
    application.setStyleSheet(APP_STYLESHEET)
