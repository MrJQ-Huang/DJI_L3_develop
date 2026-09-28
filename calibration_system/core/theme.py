"""Mist-glass/cobalt palette shared by the workbench and standalone tools."""
from string import Template
from pathlib import Path

_ASSETS = Path(__file__).resolve().parents[2] / "assets" / "ui"

COLORS = {
    "background": "#E4EBF4", "navigation": "#F5F8FD", "surface": "#F4F8FD",
    "raised": "#E5EEFA", "border": "#CBD7E7", "primary": "#2457E6",
    "accent": "#2457E6", "text": "#171B24", "muted": "#526175",
    "success": "#176343", "warning": "#805009", "error": "#AD3048",
    "primary_text": "#FFFFFF", "primary_hover": "#1B45BE",
    "pressed": "#E1E9FF", "border_hover": "#98AAC5",
    "disabled": "#7C889A", "disabled_background": "#E8EEF5",
    "subtle": "#EDF2F8", "danger_background": "#FAF0F3",
    "danger_border": "#EAC7CE", "success_border": "#BBD9CB",
    "scroll_handle": "#BDC6D2", "scroll_hover": "#929FB1",
    "canvas": "#EEF3FA", "canvas_text": "#536174", "canvas_title": "#202938",
    "plot_grid": "#DEE4ED", "plot_grid_major": "#C5CFDD", "plot_outline": "#CDD6E2",
    "axis_x": "#C43C4C", "axis_y": "#218153", "axis_z": "#2457E6",
}

# Translucency is confined to UI surfaces over this app's own static backdrop.
# No OS compositor blur, live-frame blur, graphics effects or extra render loop.
# Opaque COLORS remain usable by native dialogs, palettes and data canvases.
MATERIALS = {
    "backdrop": (
        "qlineargradient(x1:0, y1:0, x2:1, y2:1, "
        "stop:0 #D2E2F4, stop:0.32 #E8EFF8, stop:0.62 #DFE6F3, "
        "stop:1 #C9DBF0)"),
    "glass_panel": (
        "qlineargradient(x1:0, y1:0, x2:1, y2:1, "
        "stop:0 rgba(255,255,255,198), stop:0.28 rgba(249,253,255,156), "
        "stop:1 rgba(227,240,255,106))"),
    "glass_chrome": (
        "qlineargradient(x1:0, y1:0, x2:0.7, y2:1, "
        "stop:0 rgba(255,255,255,210), stop:0.45 rgba(241,248,255,152), "
        "stop:1 rgba(211,229,249,120))"),
    "glass_inset": (
        "qlineargradient(x1:0, y1:0, x2:0, y2:1, "
        "stop:0 rgba(230,240,253,176), stop:1 rgba(218,232,250,108))"),
    "glass_edge": "rgba(131,159,197,135)",
    "glass_highlight": "rgba(255,255,255,245)",
}

# Dimensions are Qt logical pixels. Keep page-local overrides out of the UI.
APP_STYLESHEET = Template("""
QWidget { color: $text; font-family: "Noto Sans CJK SC", "Microsoft YaHei", sans-serif; font-size: 13px; }
QMainWindow, QDialog, QWidget#appShell { background: $backdrop; }
QWidget#workspaceBody, QStackedWidget#pageStack, QWidget#overviewPage,
QWidget#cameraPage, QWidget#radarPage, QWidget#lidarPage, QWidget#camLidarPage { background: transparent; }
QLabel { background: transparent; border: none; }
QWidget#topBar, QWidget#bottomBar, QWidget#sidebar { background: $glass_chrome; }
QWidget#topBar { border-bottom: 1px solid $glass_edge; }
QWidget#bottomBar { border-top: 1px solid $glass_highlight; }
QWidget#sidebar { border-right: 1px solid $glass_highlight; }
QLabel#topBarTitle { font-size: 18px; font-weight: 700; }
QLabel#brandTitle, QLabel#topBarSubtitle, QLabel#pageKicker, QLabel#overviewEyebrow,
QLabel#fastCalibEyebrow, QLabel#lidarEyebrow, QLabel#sensorTag, QLabel#radarRangeEyebrow {
    color: $muted; font-size: 11px; font-weight: 600; letter-spacing: 1px;
}
QLabel#pageTitle { font-size: 23px; font-weight: 700; }
QLabel#panelTitle, QLabel#sectionTitle, QLabel#overviewTitle, QLabel#fastCalibTitle,
QLabel#lidarTitle, QLabel#sensorName, QLabel#cameraSlotTitle, QLabel#radarRangeTitle { font-size: 15px; font-weight: 600; }
QLabel#brandSubtitle, QLabel#pageSubtitle, QLabel#mutedText, QLabel#panelHint,
QLabel#cameraSlotDetail, QLabel#cameraSlotIdentity, QLabel#sensorDetail,
QLabel#fastCalibHint, QLabel#fastCalibFieldLabel, QLabel#lidarHint,
QLabel#lidarFieldLabel, QLabel#radarRangeMeta, QLabel#activityLabel { color: $muted; font-size: 12px; }
QLabel#metricTitle, QLabel#chipTitle, QLabel#fastCalibMetricLabel,
QLabel#lidarMetricLabel, QLabel#cameraSlotIndex { color: $muted; font-size: 11px; font-weight: 600; }
QLabel#metricValue, QLabel#sensorValue, QLabel#radarRangeValue {
    color: $text; font-family: "DejaVu Sans Mono", monospace; font-size: 24px; font-weight: 600;
}
QLabel#fastCalibMetricValue, QLabel#lidarMetricValue, QLabel#matrixSummary { color: $accent; font-size: 14px; font-weight: 600; }
QFrame#surfacePanel, QFrame#visualPanel, QFrame#metricPanel, QFrame#cameraMatrixPanel, QFrame#workbenchToolbar,
QFrame#sensorCard, QFrame#cameraSlot, QFrame#radarRangePanel,
QFrame#fastCalibLivePanel, QFrame#fastCalibConfigPanel, QFrame#fastCalibActionPanel,
QFrame#fastCalibLogPanel, QFrame#lidarPanel, QFrame#lidarConfigPanel,
QFrame#lidarTelemetryPanel, QFrame#lidarViewPanel, QFrame#lidarRosbagPanel {
    background: $glass_panel; border: 1px solid $glass_edge; border-radius: 10px;
    border-top-color: $glass_highlight; border-left-color: $glass_highlight;
}
QFrame#overviewBanner, QFrame#overviewHeader, QFrame#statusStrip, QFrame#sharedLogPanel,
QFrame#fastCalibHero, QFrame#fastCalibStatusPanel, QFrame#fastCalibMetricCell,
QFrame#lidarMetricCell, QFrame#lidarSummaryPanel {
    background: $glass_inset; border: 1px solid $glass_edge; border-top-color: $glass_highlight; border-radius: 7px;
}
QLabel#lidarConfigTitle { font-size: 15px; font-weight: 600; }
QLabel#lidarConfigHint, QLabel#lidarTelemetryHint, QLabel#lidarInfoKey { color: $muted; font-size: 12px; }
QLabel#lidarInfoValue, QLabel#lidarRosbagStatus { color: $text; font-size: 12px; }
QLabel#lidarStatusDot { background: $muted; border-radius: 5px; }
QLabel#lidarStatusDot[state="online"] { background: $success; }
QLabel#lidarStatusDot[state="offline"], QLabel#lidarStatusDot[state="error"] { background: $error; }
QLabel#lidarState[tone="neutral"] { color: $muted; }
QLabel#lidarState[tone="error"] { color: $error; }
QLabel#lidarState[tone="stale"] { color: $warning; }
QLabel#lidarStatusDot[tone="neutral"] { background: $muted; }
QLabel#lidarStatusDot[tone="error"] { background: $error; }
QLabel#lidarStatusDot[tone="stale"] { background: $warning; }
QFrame#cameraSlot[availability="connected"] { border-color: $success_border; }
QFrame#cameraSlot[availability="unavailable"] { border-color: $danger_border; }
QFrame#statusChip, QFrame#stateMark { background: $glass_inset; border: 1px solid $glass_edge; border-radius: 6px; }
QLabel#chipValue, QLabel#stateText { font-size: 12px; font-weight: 600; }
QLabel#statusDot, QLabel#stateDot { background: $muted; border-radius: 3px; }
QFrame#statusChip[state="online"] QLabel#statusDot, QLabel#stateDot[state="online"] { background: $success; }
QFrame#statusChip[state="warning"] QLabel#statusDot, QLabel#stateDot[state="warning"] { background: $warning; }
QFrame#statusChip[state="offline"] QLabel#statusDot, QFrame#statusChip[state="error"] QLabel#statusDot,
QLabel#stateDot[state="offline"], QLabel#stateDot[state="error"] { background: $error; }
QLabel#statusBadge, QLabel#overviewState, QLabel#workspaceState, QLabel#fastCalibState {
    background: $glass_inset; color: $muted; padding: 5px 10px; border: 1px solid $glass_edge; border-radius: 5px;
}
QLabel[state="online"], QLabel[state="good"], QLabel#radarRangeStatus[active="true"] { color: $success; }
QLabel[state="warning"], QLabel#radarRangeStatus { color: $warning; }
QLabel[state="error"], QLabel[state="bad"], QLabel[state="offline"] { color: $error; }
QLabel#statusBadge[state="warning"], QLabel#fastCalibState[state="warning"] { color: $warning; }
QLabel#statusBadge[state="online"], QLabel#fastCalibState[state="online"] { color: $success; }
QLabel#statusBadge[state="error"], QLabel#fastCalibState[state="error"] { color: $error; }
QLabel#readout, QLabel#fastCalibReadout, QLabel#lidarReadout {
    background: $glass_inset; border: 1px solid $glass_edge; border-radius: 5px; padding: 5px 8px; color: $muted;
}
QLabel#cameraViewport, QLabel#fastCalibViewport { background: $canvas; color: $canvas_text; border: 1px solid $border; border-radius: 6px; }
QLabel#previewTitle { color: $text; font-size: 12px; }
QPushButton, QToolButton {
    background: $glass_panel; color: $text; border: 1px solid $glass_edge; border-radius: 5px; padding: 6px 10px; min-height: 20px;
    border-top-color: $glass_highlight;
}
QPushButton:hover, QToolButton:hover { background: $raised; border-color: $border_hover; }
QPushButton:pressed, QToolButton:pressed { background: $pressed; }
QPushButton:focus, QToolButton:focus { border: 1px solid $accent; }
QPushButton:checked, QToolButton:checked { background: $raised; border-color: $accent; }
QPushButton#primaryButton, QPushButton#fastCalibPrimaryButton, QPushButton#lidarPrimaryButton {
    background: $primary; color: $primary_text; border-color: $primary; font-weight: 700;
}
QPushButton#primaryButton:hover, QPushButton#fastCalibPrimaryButton:hover,
QPushButton#lidarPrimaryButton:hover { background: $primary_hover; border-color: $primary_hover; }
QPushButton#dangerButton, QPushButton#fastCalibDangerButton, QPushButton#lidarDangerButton {
    color: $error; background: $danger_background; border-color: $danger_border;
}
QPushButton:disabled, QToolButton:disabled, QPushButton#primaryButton:disabled,
QPushButton#fastCalibPrimaryButton:disabled, QPushButton#lidarPrimaryButton:disabled,
QPushButton#fastCalibDangerButton:disabled, QPushButton#lidarDangerButton:disabled {
    background: $disabled_background; color: $disabled; border-color: $border;
}
QPushButton#navButton {
    background: transparent; color: $muted; border: none; border-left: 3px solid transparent;
    border-radius: 5px; text-align: left; padding: 9px 12px; font-weight: 600;
}
QPushButton#navButton:hover { background: $subtle; color: $text; }
QPushButton#navButton:checked { background: $raised; color: $accent; border-left: 3px solid $accent; }
QPushButton#sidebarToggle { color: $muted; padding: 4px 6px; min-height: 22px; }
QPushButton#sidebarToggle:checked { background: $surface; border-color: $border; }
QPushButton#sidebarToggle:hover, QPushButton#sidebarToggle:focus { color: $accent; border-color: $accent; }
QPushButton#slotAction, QPushButton#matrixAction, QPushButton#sensorAction { padding: 4px 8px; min-height: 18px; font-size: 12px; }
QLabel#fastCalibState { background: transparent; border: none; padding: 3px 0; }
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {
    background: $navigation; border: 1px solid $border; border-radius: 4px; padding: 5px 7px;
    min-height: 20px; selection-background-color: $primary; selection-color: $primary_text;
}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus { border-color: $accent; }
QLineEdit:read-only { color: $muted; }
QLineEdit:disabled, QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled { color: $disabled; background: $disabled_background; }
QComboBox QAbstractItemView { background: $surface; color: $text; selection-background-color: $primary; selection-color: $primary_text; }
QComboBox { padding-right: 22px; }
QComboBox::drop-down { border: none; width: 22px; }
QComboBox::down-arrow { image: url("$arrow_down"); width: 10px; height: 7px; }
QSpinBox, QDoubleSpinBox { padding-right: 22px; }
QSpinBox::up-button, QDoubleSpinBox::up-button {
    subcontrol-origin: border; subcontrol-position: top right;
    width: 19px; background: $subtle; border: none; border-top-right-radius: 4px;
}
QSpinBox::down-button, QDoubleSpinBox::down-button {
    subcontrol-origin: border; subcontrol-position: bottom right;
    width: 19px; background: $subtle; border: none; border-bottom-right-radius: 4px;
}
QSpinBox::up-arrow, QDoubleSpinBox::up-arrow { image: url("$arrow_up"); width: 9px; height: 6px; }
QSpinBox::down-arrow, QDoubleSpinBox::down-arrow { image: url("$arrow_down"); width: 9px; height: 6px; }
QCheckBox { spacing: 7px; background: transparent; }
QCheckBox::indicator { width: 15px; height: 15px; border: 1px solid $border_hover; border-radius: 3px; background: $navigation; }
QCheckBox::indicator:checked { background: $accent; border-color: $accent; image: url("$check_icon"); }
QCheckBox::indicator:disabled { border-color: $border; background: $surface; }
QSlider::groove:horizontal { background: $border; height: 4px; border-radius: 2px; }
QSlider::sub-page:horizontal { background: $accent; border-radius: 2px; }
QSlider::handle:horizontal { background: $accent; width: 13px; margin: -5px 0; border-radius: 6px; }
QTabWidget::pane { border: 1px solid $glass_edge; border-top-color: $glass_highlight; border-radius: 8px; background: $glass_panel; }
QTabBar::base { background: $border; border: none; }
QTabBar::tab { background: transparent; color: $muted; border: none; border-bottom: 2px solid transparent; padding: 9px 16px; }
QTabBar::tab:selected { color: $accent; background: $glass_panel; border-bottom: 2px solid $accent; }
QTabBar::tab:hover { color: $text; background: $raised; }
QTabBar::tab:disabled { color: $disabled; }
QScrollArea { border: none; background: transparent; }
QWidget#pageViewport, QWidget#cameraMatrixHost { background: transparent; }
QScrollBar:vertical { background: transparent; width: 9px; margin: 0; }
QScrollBar:horizontal { background: transparent; height: 9px; margin: 0; }
QScrollBar::handle { background: $scroll_handle; border-radius: 4px; min-height: 25px; min-width: 25px; }
QScrollBar::handle:hover { background: $scroll_hover; }
QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
QScrollBar::add-page, QScrollBar::sub-page { background: transparent; }
QSplitter::handle { background: $glass_edge; }
QSplitter::handle:hover { background: $accent; }
QPlainTextEdit, QTextEdit, QTableWidget, QTreeView, QListView {
    background: $glass_panel; color: $text; border: 1px solid $glass_edge; border-radius: 5px;
    selection-background-color: $raised; selection-color: $text; alternate-background-color: $subtle;
}
QPlainTextEdit, QTextEdit { padding: 6px; font-family: "DejaVu Sans Mono", "Noto Sans CJK SC", monospace; font-size: 12px; }
QTableWidget { gridline-color: $border; }
QHeaderView::section { background: $subtle; color: $muted; padding: 7px; border: none; border-right: 1px solid $border; }
QTableCornerButton::section { background: $subtle; border: none; }
QToolTip { background: $surface; color: $text; border: 1px solid $border_hover; padding: 5px; }
QMenu { background: $surface; color: $text; border: 1px solid $border; }
QMenu::item:selected { background: $raised; }
QProgressBar { border: 1px solid $border; border-radius: 4px; background: $navigation; text-align: center; }
QProgressBar::chunk { background: $primary; }
""").substitute({**COLORS, **MATERIALS}, arrow_up=(_ASSETS / "chevron-up.svg").as_posix(),
                arrow_down=(_ASSETS / "chevron-down.svg").as_posix(),
                check_icon=(_ASSETS / "check.svg").as_posix())


def apply_theme(application):
    """Fusion primitives and native palette keep dialogs and QSS consistent."""
    from PyQt5.QtGui import QColor, QPalette

    application.setStyle("Fusion")
    palette = QPalette()
    for role, name in (
        (QPalette.Window, "background"), (QPalette.WindowText, "text"),
        (QPalette.Base, "navigation"), (QPalette.AlternateBase, "subtle"),
        (QPalette.Text, "text"), (QPalette.Button, "surface"),
        (QPalette.ButtonText, "text"), (QPalette.Highlight, "primary"),
        (QPalette.HighlightedText, "primary_text"), (QPalette.ToolTipBase, "surface"),
        (QPalette.ToolTipText, "text"), (QPalette.Link, "accent"),
    ):
        palette.setColor(role, QColor(COLORS[name]))
    for role in (QPalette.Text, QPalette.ButtonText, QPalette.WindowText):
        palette.setColor(QPalette.Disabled, role, QColor(COLORS["disabled"]))
    application.setPalette(palette)
    application.setStyleSheet(APP_STYLESHEET)
