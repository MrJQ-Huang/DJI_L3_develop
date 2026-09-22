"""Visual theme for the desktop calibration workstation."""

APP_STYLESHEET = """
* {
    outline: 0;
}
QWidget {
    background: #0B0F14;
    color: #E6EDF3;
    font-family: "Noto Sans CJK SC", "Microsoft YaHei", sans-serif;
    font-size: 13px;
}
QLabel {
    background: transparent;
}
QMainWindow, QWidget#appShell, QWidget#workspaceBody, QStackedWidget#pageStack {
    background: #0B0F14;
}
QWidget#topBar {
    background: #111820;
    border-bottom: 1px solid #26313D;
}
QWidget#bottomBar {
    background: #111820;
    border-top: 1px solid #26313D;
}
QWidget#sidebar {
    background: #0F151C;
    border-right: 1px solid #26313D;
}
QLabel#brandTitle, QLabel#topBarTitle {
    color: #E6EDF3;
    font-size: 18px;
    font-weight: 700;
}
QLabel#brandSubtitle, QLabel#topBarSubtitle, QLabel#pageSubtitle,
QLabel#mutedText {
    color: #8B98A7;
}
QLabel#topBarSubtitle {
    font-size: 10px;
    letter-spacing: 1px;
}
QLabel#pageKicker {
    color: #42B8FF;
    font-size: 10px;
    font-weight: 700;
}
QLabel#pageTitle {
    color: #E6EDF3;
    font-size: 22px;
    font-weight: 700;
}
QLabel#sectionTitle, QLabel#panelTitle {
    color: #E6EDF3;
    font-size: 15px;
    font-weight: 600;
}
QLabel#overviewTitle {
    color: #E6EDF3;
    font-size: 18px;
    font-weight: 700;
}
QLabel#overviewState {
    color: #42B8FF;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 1px;
}
QLabel#metricTitle, QLabel#chipTitle {
    color: #8B98A7;
    font-size: 10px;
    font-weight: 700;
    letter-spacing: 0.6px;
}
QLabel#metricValue {
    color: #E6EDF3;
    font-size: 22px;
    font-weight: 700;
}
QLabel#overviewRowValue {
    color: #C4D0DB;
    font-weight: 600;
}
QFrame#surfacePanel, QFrame#metricPanel, QFrame#overviewBanner,
QFrame#visualPanel, QFrame#statusStrip {
    background: #151D26;
    border: 1px solid #26313D;
    border-radius: 6px;
}
QFrame#metricPanel {
    background: #111820;
}
QFrame#overviewBanner {
    background: #111820;
}
QFrame#statusStrip {
    background: #111820;
}
QFrame#statusChip {
    background: #151D26;
    border: 1px solid #26313D;
    border-radius: 5px;
}
QFrame#statusChip[state="online"] {
    border-color: #225F4D;
}
QFrame#statusChip[state="warning"] {
    border-color: #6B5720;
}
QFrame#statusChip[state="offline"] {
    border-color: #4A3034;
}
QLabel#statusDot {
    background: #8B98A7;
    border-radius: 3px;
}
QFrame#statusChip[state="online"] QLabel#statusDot {
    background: #38D996;
}
QFrame#statusChip[state="warning"] QLabel#statusDot {
    background: #F2C94C;
}
QFrame#statusChip[state="offline"] QLabel#statusDot {
    background: #FF5C5C;
}
QLabel#chipValue {
    color: #E6EDF3;
    font-size: 11px;
    font-weight: 600;
}
QPushButton {
    background: #151D26;
    color: #D5DEE7;
    border: 1px solid #354352;
    border-radius: 5px;
    padding: 7px 12px;
    min-height: 20px;
}
QPushButton:hover {
    background: #19232E;
    border-color: #42B8FF;
}
QPushButton:pressed {
    background: #202D39;
}
QPushButton:disabled {
    color: #5C6875;
    background: #111820;
    border-color: #26313D;
}
QPushButton#navButton {
    background: transparent;
    border: 1px solid transparent;
    border-radius: 5px;
    padding: 10px 12px;
    text-align: left;
    color: #8B98A7;
    font-weight: 600;
}
QPushButton#navButton:hover {
    background: #151D26;
    color: #E6EDF3;
}
QPushButton#navButton:checked {
    background: #162D3E;
    border-color: #245C7C;
    color: #42B8FF;
}
QPushButton#primaryButton {
    background: #176B96;
    color: #F5FBFF;
    border-color: #238DC1;
    font-weight: 700;
}
QPushButton#primaryButton:hover {
    background: #1D7EAC;
}
QPushButton#quickButton {
    text-align: left;
    background: #151D26;
}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit {
    background: #0F151C;
    color: #E6EDF3;
    border: 1px solid #354352;
    border-radius: 4px;
    padding: 5px 7px;
    selection-background-color: #245C7C;
    selection-color: #F5FBFF;
}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus,
QPlainTextEdit:focus {
    border-color: #42B8FF;
}
QComboBox QAbstractItemView {
    background: #151D26;
    color: #E6EDF3;
    border: 1px solid #354352;
    selection-background-color: #245C7C;
}
QTableWidget {
    background: #0F151C;
    alternate-background-color: #111820;
    color: #D5DEE7;
    border: 1px solid #26313D;
    border-radius: 5px;
    gridline-color: #202B36;
    selection-background-color: #1B4D68;
    selection-color: #F5FBFF;
}
QHeaderView::section {
    background: #151D26;
    color: #8B98A7;
    border: 0;
    border-right: 1px solid #26313D;
    border-bottom: 1px solid #26313D;
    padding: 7px;
    font-weight: 700;
}
QTableWidget::item:selected {
    background: #1B4D68;
    color: #F5FBFF;
}
QCheckBox {
    spacing: 7px;
    color: #D5DEE7;
}
QCheckBox::indicator {
    width: 14px;
    height: 14px;
    border: 1px solid #526273;
    border-radius: 3px;
    background: #0F151C;
}
QCheckBox::indicator:checked {
    background: #238DC1;
    border-color: #42B8FF;
}
QSlider::groove:horizontal {
    height: 5px;
    background: #26313D;
    border-radius: 2px;
}
QSlider::handle:horizontal {
    background: #42B8FF;
    width: 15px;
    margin: -5px 0;
    border-radius: 7px;
}
QScrollBar:horizontal, QScrollBar:vertical {
    background: #0F151C;
    border: 0;
}
QScrollBar::handle:horizontal, QScrollBar::handle:vertical {
    background: #354352;
    border-radius: 4px;
}
QScrollBar::add-line, QScrollBar::sub-line {
    background: transparent;
    border: 0;
}
QLabel#statusBadge {
    background: #162D3E;
    color: #42B8FF;
    border: 1px solid #245C7C;
    border-radius: 5px;
    padding: 5px 10px;
    font-weight: 600;
}
QLabel#readout {
    background: #0F151C;
    color: #C4D0DB;
    border: 1px solid #202B36;
    border-radius: 4px;
    padding: 8px;
}
QLabel#cameraViewport {
    background: #080C10;
    color: #8B98A7;
    border: 1px solid #26313D;
    border-radius: 5px;
}
QLabel#previewTitle {
    color: #8B98A7;
    font-size: 11px;
    font-weight: 600;
}
QPlainTextEdit#logView {
    background: #080C10;
    color: #8B98A7;
    border-color: #202B36;
    font-family: "JetBrains Mono", "DejaVu Sans Mono", monospace;
    font-size: 11px;
}
QToolTip {
    background: #151D26;
    color: #E6EDF3;
    border: 1px solid #354352;
    padding: 5px;
}

/* Second-pass workstation scale and palette overrides. */
QWidget {
    background: #0D151B;
    color: #F1F5F7;
    font-family: "Noto Sans CJK SC", "Source Han Sans CN", "Microsoft YaHei", sans-serif;
    font-size: 14px;
}
QMainWindow, QWidget#appShell, QWidget#workspaceBody, QStackedWidget#pageStack {
    background: #0D151B;
}
QWidget#topBar {
    background: #111D25;
    border-bottom: 1px solid #30434F;
}
QWidget#bottomBar {
    background: #101A21;
    border-top: 1px solid #30434F;
}
QWidget#sidebar {
    background: #101A21;
    border-right: 1px solid #30434F;
}
QLabel#brandTitle, QLabel#topBarTitle {
    color: #F1F5F7;
    font-size: 20px;
    font-weight: 800;
}
QLabel#brandSubtitle, QLabel#topBarSubtitle, QLabel#pageSubtitle,
QLabel#mutedText {
    color: #A9B8C2;
}
QLabel#topBarSubtitle {
    font-size: 11px;
}
QLabel#pageKicker {
    color: #55D6BE;
    font-size: 12px;
    font-weight: 800;
}
QLabel#pageKicker[page="camera"], QLabel#pageTitle[page="camera"] {
    color: #8AB8FF;
}
QLabel#pageKicker[page="radar"], QLabel#pageTitle[page="radar"] {
    color: #F0C97F;
}
QLabel#pageKicker[page="lidar"], QLabel#pageTitle[page="lidar"] {
    color: #A0DBA0;
}
QLabel#pageTitle {
    color: #F8FBFC;
    font-size: 28px;
    font-weight: 800;
}
QLabel#pageSubtitle {
    font-size: 14px;
}
QLabel#sectionTitle, QLabel#panelTitle {
    color: #F1F5F7;
    font-size: 18px;
    font-weight: 700;
}
QLabel#overviewTitle {
    color: #F8FBFC;
    font-size: 24px;
    font-weight: 800;
}
QLabel#overviewState {
    color: #55D6BE;
    font-size: 13px;
    font-weight: 800;
}
QLabel#metricTitle, QLabel#chipTitle {
    color: #A9B8C2;
    font-size: 12px;
    font-weight: 800;
}
QLabel#metricValue {
    color: #F8FBFC;
    font-size: 28px;
    font-weight: 800;
}
QLabel#overviewRowValue {
    color: #F1F5F7;
    font-size: 14px;
    font-weight: 700;
}
QFrame#surfacePanel, QFrame#metricPanel, QFrame#overviewBanner,
QFrame#visualPanel, QFrame#statusStrip {
    background: #192832;
    border: 1px solid #30434F;
    border-radius: 8px;
}
QFrame#metricPanel {
    background: #16242D;
}
QFrame#overviewBanner {
    background: #15232C;
}
QFrame#statusStrip {
    background: #15232C;
}
QFrame#statusChip {
    background: #182831;
    border: 1px solid #3B5260;
    border-radius: 7px;
}
QFrame#statusChip[state="online"] {
    border-color: #2C9E83;
}
QFrame#statusChip[state="warning"] {
    border-color: #B7863D;
}
QFrame#statusChip[state="offline"] {
    border-color: #A14E5B;
}
QLabel#statusDot {
    background: #8396A1;
}
QFrame#statusChip[state="online"] QLabel#statusDot {
    background: #55D6BE;
}
QFrame#statusChip[state="warning"] QLabel#statusDot {
    background: #FFB86B;
}
QFrame#statusChip[state="offline"] QLabel#statusDot {
    background: #FF7181;
}
QLabel#chipValue {
    color: #F1F5F7;
    font-size: 13px;
    font-weight: 700;
}
QPushButton {
    background: #1E303A;
    color: #F1F5F7;
    border: 1px solid #45606D;
    border-radius: 6px;
    padding: 9px 15px;
    min-height: 30px;
    font-size: 14px;
    font-weight: 600;
}
QPushButton:hover {
    background: #27404B;
    border-color: #55D6BE;
}
QPushButton:pressed {
    background: #345460;
}
QPushButton:disabled {
    color: #657781;
    background: #152129;
    border-color: #2B3C46;
}
QPushButton#navButton {
    border-radius: 7px;
    padding: 12px 15px;
    min-height: 28px;
    color: #A9B8C2;
    font-size: 15px;
    font-weight: 700;
}
QPushButton#navButton:hover {
    background: #1B303A;
    color: #F1F5F7;
}
QPushButton#navButton:checked {
    background: #18473F;
    border-color: #2C9E83;
    color: #71E5CF;
}
QPushButton#primaryButton {
    background: #1D8E78;
    color: #F7FFFD;
    border-color: #55D6BE;
    font-weight: 800;
}
QPushButton#primaryButton:hover {
    background: #26A78D;
}
QPushButton#quickButton {
    background: #1C303A;
    border-color: #45606D;
    font-size: 15px;
    min-height: 34px;
}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit {
    background: #101B22;
    color: #F1F5F7;
    border: 1px solid #45606D;
    border-radius: 5px;
    padding: 7px 9px;
    min-height: 22px;
    font-size: 14px;
}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus,
QPlainTextEdit:focus {
    border-color: #55D6BE;
}
QComboBox QAbstractItemView {
    background: #192832;
    color: #F1F5F7;
    border: 1px solid #45606D;
    selection-background-color: #236F61;
}
QTableWidget {
    background: #101B22;
    alternate-background-color: #15232C;
    color: #E4EDF0;
    border: 1px solid #30434F;
    border-radius: 6px;
    gridline-color: #263A45;
    selection-background-color: #236F61;
    selection-color: #F8FBFC;
    font-size: 13px;
}
QHeaderView::section {
    background: #1B303A;
    color: #C3D1D7;
    border-right: 1px solid #30434F;
    border-bottom: 1px solid #30434F;
    padding: 9px 8px;
    font-size: 13px;
    font-weight: 800;
}
QCheckBox {
    spacing: 8px;
    color: #E4EDF0;
    font-size: 14px;
}
QCheckBox::indicator {
    width: 16px;
    height: 16px;
    border: 1px solid #607783;
    background: #101B22;
}
QCheckBox::indicator:checked {
    background: #1D8E78;
    border-color: #55D6BE;
}
QSlider::groove:horizontal {
    height: 7px;
    background: #30434F;
}
QSlider::handle:horizontal {
    background: #55D6BE;
    width: 17px;
    margin: -5px 0;
}
QLabel#statusBadge {
    background: #194B43;
    color: #71E5CF;
    border-color: #2C9E83;
    border-radius: 7px;
    padding: 8px 13px;
    font-size: 13px;
    font-weight: 800;
}
QLabel#readout {
    background: #101B22;
    color: #DDE8EB;
    border-color: #30434F;
    border-radius: 5px;
    padding: 10px;
    font-size: 14px;
}
QLabel#cameraViewport {
    background: #080F13;
    color: #A9B8C2;
    border-color: #30434F;
}
QLabel#previewTitle {
    color: #C3D1D7;
    font-size: 13px;
    font-weight: 700;
}
QPlainTextEdit#logView {
    background: #0A1217;
    color: #A9B8C2;
    border-color: #30434F;
    font-size: 12px;
}
QLabel {
    background: transparent;
}
QFrame#statusChip[sensor="camera"][state="neutral"] {
    border-color: #5B9EFF;
}
QFrame#statusChip[sensor="radar"][state="neutral"] {
    border-color: #E4B65C;
}
QFrame#statusChip[sensor="lidar"][state="neutral"] {
    border-color: #8BCB8B;
}
QFrame#statusChip[sensor="camera"][state="neutral"] QLabel#statusDot {
    background: #5B9EFF;
}
QFrame#statusChip[sensor="radar"][state="neutral"] QLabel#statusDot {
    background: #E4B65C;
}
QFrame#statusChip[sensor="lidar"][state="neutral"] QLabel#statusDot {
    background: #8BCB8B;
}

/* Third-pass workstation palette: neutral graphite surfaces with clear sensor accents. */
QWidget {
    background: #0F1518;
    color: #F3F2EC;
    font-size: 15px;
}
QMainWindow, QWidget#appShell, QWidget#workspaceBody, QStackedWidget#pageStack {
    background: #0F1518;
}
QWidget#topBar {
    background: #151E21;
    border-bottom: 1px solid #34484D;
}
QWidget#bottomBar {
    background: #131B1E;
    border-top: 1px solid #34484D;
}
QWidget#sidebar {
    background: #141C1F;
    border-right: 1px solid #34484D;
}
QLabel#brandTitle, QLabel#topBarTitle {
    color: #F7F5ED;
    font-size: 21px;
    font-weight: 800;
}
QLabel#brandSubtitle, QLabel#topBarSubtitle, QLabel#pageSubtitle,
QLabel#mutedText {
    color: #AEBDBD;
}
QLabel#topBarSubtitle {
    color: #98ACAD;
    font-size: 12px;
    font-weight: 700;
    letter-spacing: 1px;
}
QLabel#pageKicker {
    color: #58D5C5;
    font-size: 13px;
    font-weight: 800;
}
QLabel#pageTitle {
    color: #F7F5ED;
    font-size: 30px;
    font-weight: 800;
}
QLabel#pageSubtitle {
    color: #B7C4C2;
    font-size: 15px;
}
QLabel#sectionTitle, QLabel#panelTitle {
    color: #F1F2EB;
    font-size: 19px;
    font-weight: 800;
}
QLabel#overviewTitle {
    color: #F7F5ED;
    font-size: 25px;
    font-weight: 800;
}
QFrame#surfacePanel, QFrame#metricPanel, QFrame#overviewBanner,
QFrame#visualPanel, QFrame#statusStrip {
    background: #1A292E;
    border: 1px solid #385158;
    border-radius: 8px;
}
QFrame#metricPanel {
    background: #18262B;
}
QFrame#overviewBanner, QFrame#statusStrip {
    background: #17252A;
}
QFrame#statusChip {
    background: #1A292E;
    border: 1px solid #4A6064;
    border-radius: 8px;
}
QFrame#statusChip[state="online"] {
    border-color: #3DAD8D;
}
QFrame#statusChip[state="warning"] {
    border-color: #C29145;
}
QFrame#statusChip[state="offline"] {
    border-color: #AE5662;
}
QLabel#chipTitle {
    color: #AABDBB;
    font-size: 12px;
    font-weight: 800;
}
QLabel#chipValue {
    color: #F4F5ED;
    font-size: 14px;
    font-weight: 800;
}
QPushButton {
    background: #22343A;
    color: #F2F3ED;
    border: 1px solid #4A6268;
    border-radius: 6px;
    padding: 9px 15px;
    min-height: 32px;
    font-size: 15px;
    font-weight: 700;
}
QPushButton:hover {
    background: #2B454B;
    border-color: #62D4C5;
}
QPushButton:pressed {
    background: #34565C;
}
QPushButton:disabled {
    color: #6D7C7D;
    background: #182326;
    border-color: #2B3B40;
}
QPushButton#navButton {
    background: transparent;
    border-color: transparent;
    border-radius: 7px;
    padding: 12px 15px;
    min-height: 32px;
    color: #AEBDBD;
    font-size: 16px;
    font-weight: 800;
}
QPushButton#navButton:hover {
    background: #1D3035;
    color: #F1F2EB;
}
QPushButton#navButton:checked {
    background: #1B5149;
    border-color: #3DAD8D;
    color: #79E7D5;
}
QPushButton#primaryButton {
    background: #208C78;
    border-color: #62D4C5;
    color: #F7FFFC;
    font-weight: 800;
}
QPushButton#primaryButton:hover {
    background: #2BA58E;
}
QPushButton#quickButton {
    background: #1E3339;
    border-color: #4A6268;
    min-height: 38px;
}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit {
    background: #111C20;
    color: #F1F3ED;
    border: 1px solid #4A6268;
    border-radius: 5px;
    padding: 8px 10px;
    min-height: 26px;
    font-size: 15px;
}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus,
QPlainTextEdit:focus {
    border-color: #62D4C5;
}
QComboBox QAbstractItemView {
    background: #1A292E;
    color: #F1F3ED;
    border-color: #4A6268;
    selection-background-color: #287B6D;
}
QTableWidget {
    background: #111C20;
    alternate-background-color: #17272C;
    color: #E9EFEC;
    border-color: #385158;
    gridline-color: #2B4248;
    selection-background-color: #287B6D;
    selection-color: #F7FFFC;
    font-size: 14px;
}
QHeaderView::section {
    background: #21373D;
    color: #D1DEDB;
    border-right: 1px solid #385158;
    border-bottom: 1px solid #385158;
    padding: 10px 9px;
    font-size: 14px;
    font-weight: 800;
}
QCheckBox {
    spacing: 8px;
    color: #E9EFEC;
    font-size: 15px;
}
QCheckBox::indicator {
    width: 17px;
    height: 17px;
    border: 1px solid #6D8588;
    background: #111C20;
}
QCheckBox::indicator:checked {
    background: #208C78;
    border-color: #62D4C5;
}
QSlider::groove:horizontal {
    height: 7px;
    background: #30484E;
}
QSlider::handle:horizontal {
    background: #62D4C5;
    width: 18px;
    margin: -6px 0;
}
QLabel#statusBadge {
    background: #1C5047;
    color: #79E7D5;
    border-color: #3DAD8D;
    border-radius: 7px;
    padding: 9px 14px;
    font-size: 14px;
    font-weight: 800;
}
QLabel#readout {
    background: #111C20;
    color: #E4EEEA;
    border-color: #385158;
    border-radius: 5px;
    padding: 10px;
    font-size: 15px;
}
QLabel#cameraViewport {
    background: #090F12;
    color: #AEBDBD;
    border-color: #385158;
    border-radius: 6px;
    font-size: 15px;
}
QLabel#previewTitle {
    color: #D1DEDB;
    font-size: 14px;
    font-weight: 800;
}
QPlainTextEdit#logView {
    background: #0A1215;
    color: #AEBDBD;
    border-color: #30484E;
    font-size: 13px;
}
QFrame#statusChip[sensor="camera"][state="neutral"] {
    border-color: #6F9FFF;
}
QFrame#statusChip[sensor="radar"][state="neutral"] {
    border-color: #E6B867;
}
QFrame#statusChip[sensor="lidar"][state="neutral"] {
    border-color: #86CC8C;
}
QFrame#statusChip[sensor="camera"][state="neutral"] QLabel#statusDot {
    background: #6F9FFF;
}
QFrame#statusChip[sensor="radar"][state="neutral"] QLabel#statusDot {
    background: #E6B867;
}
QFrame#statusChip[sensor="lidar"][state="neutral"] QLabel#statusDot {
    background: #86CC8C;
}
QLabel {
    background: transparent;
}

/* Fourth-pass sky-blue industrial workstation theme. */
QWidget {
    background: #E5F3FA;
    color: #17384D;
    font-size: 14px;
}
QMainWindow, QWidget#appShell, QWidget#workspaceBody, QStackedWidget#pageStack {
    background: #E5F3FA;
}
QWidget#topBar {
    background: #123E5A;
    border-bottom: 1px solid #2E6A89;
}
QWidget#bottomBar {
    background: #D4EAF4;
    border-top: 1px solid #A4C9DB;
}
QWidget#sidebar {
    background: #174E6D;
    border-right: 1px solid #2C6D8D;
}
QLabel#brandTitle, QLabel#topBarTitle {
    color: #F7FCFF;
    font-size: 20px;
    font-weight: 800;
}
QLabel#brandSubtitle, QLabel#topBarSubtitle {
    color: #BBD9E7;
}
QLabel#topBarSubtitle {
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 1px;
}
QLabel#pageKicker {
    color: #237EA8;
    font-size: 12px;
    font-weight: 800;
}
QLabel#pageTitle {
    color: #123E5A;
    font-size: 28px;
    font-weight: 800;
}
QLabel#pageSubtitle, QLabel#mutedText {
    color: #58778A;
}
QLabel#pageSubtitle {
    font-size: 14px;
}
QLabel#sectionTitle, QLabel#panelTitle {
    color: #17384D;
    font-size: 18px;
    font-weight: 800;
}
QFrame#surfacePanel, QFrame#metricPanel, QFrame#overviewBanner,
QFrame#visualPanel, QFrame#statusStrip {
    background: #F7FCFE;
    border: 1px solid #A8CCDD;
    border-radius: 8px;
}
QFrame#metricPanel {
    background: #EEF8FC;
}
QFrame#overviewBanner, QFrame#statusStrip {
    background: #EFF8FC;
}
QFrame#statusChip {
    background: #F5FBFE;
    border: 1px solid #7BAFC8;
    border-radius: 7px;
}
QFrame#statusChip[state="online"] {
    border-color: #4D9A77;
}
QFrame#statusChip[state="warning"] {
    border-color: #C28A32;
}
QFrame#statusChip[state="offline"] {
    border-color: #C4616B;
}
QLabel#chipTitle {
    color: #5A788A;
    font-size: 11px;
    font-weight: 800;
}
QLabel#chipValue {
    color: #17384D;
    font-size: 13px;
    font-weight: 800;
}
QPushButton {
    background: #F7FCFE;
    color: #17384D;
    border: 1px solid #84B5CB;
    border-radius: 6px;
    padding: 8px 13px;
    min-height: 30px;
    font-size: 14px;
    font-weight: 700;
}
QPushButton:hover {
    background: #DDF2FB;
    border-color: #2F9ED0;
}
QPushButton:pressed {
    background: #C4E5F2;
}
QPushButton:disabled {
    color: #91A8B5;
    background: #E5F1F6;
    border-color: #C2D9E3;
}
QPushButton#navButton {
    background: transparent;
    border-color: transparent;
    border-radius: 6px;
    padding: 11px 13px;
    min-height: 30px;
    color: #C2DFEB;
    font-size: 15px;
    font-weight: 800;
}
QPushButton#navButton:hover {
    background: #236284;
    color: #FFFFFF;
}
QPushButton#navButton:checked {
    background: #2F9ED0;
    border-color: #7BD1F1;
    color: #FFFFFF;
}
QPushButton#primaryButton {
    background: #2F9ED0;
    border-color: #16759F;
    color: #FFFFFF;
    font-weight: 800;
}
QPushButton#primaryButton:hover {
    background: #238BB9;
}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPlainTextEdit {
    background: #F9FDFF;
    color: #17384D;
    border: 1px solid #8FBBD0;
    border-radius: 5px;
    padding: 7px 9px;
    min-height: 24px;
    font-size: 14px;
}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus,
QPlainTextEdit:focus {
    border-color: #2F9ED0;
}
QComboBox QAbstractItemView {
    background: #F7FCFE;
    color: #17384D;
    border-color: #8FBBD0;
    selection-background-color: #BEE6F5;
    selection-color: #123E5A;
}
QTableWidget {
    background: #F8FCFE;
    alternate-background-color: #EAF5FA;
    color: #17384D;
    border-color: #A8CCDD;
    gridline-color: #C4DDE8;
    selection-background-color: #B9E1F0;
    selection-color: #123E5A;
    font-size: 13px;
}
QHeaderView::section {
    background: #D4ECF6;
    color: #174E6D;
    border-right: 1px solid #A8CCDD;
    border-bottom: 1px solid #A8CCDD;
    padding: 8px 7px;
    font-size: 13px;
    font-weight: 800;
}
QCheckBox {
    spacing: 7px;
    color: #17384D;
    font-size: 14px;
}
QCheckBox::indicator {
    width: 16px;
    height: 16px;
    border: 1px solid #719CAF;
    background: #F8FCFE;
}
QCheckBox::indicator:checked {
    background: #2F9ED0;
    border-color: #16759F;
}
QSlider::groove:horizontal {
    height: 6px;
    background: #B8D8E5;
}
QSlider::handle:horizontal {
    background: #2F9ED0;
    width: 17px;
    margin: -5px 0;
}
QLabel#statusBadge {
    background: #D6F0FA;
    color: #176D93;
    border-color: #5CAED0;
    border-radius: 6px;
    padding: 7px 12px;
    font-size: 13px;
    font-weight: 800;
}
QLabel#statusBadge[state="online"] {
    background: #DDF3E8;
    color: #18835E;
    border-color: #5B9E7E;
}
QLabel#statusBadge[state="warning"] {
    background: #FFF0CB;
    color: #9A6513;
    border-color: #C29145;
}
QLabel#statusBadge[state="error"] {
    background: #FFE0E5;
    color: #A3424E;
    border-color: #C4616B;
}
QLabel#readout {
    background: #EDF8FC;
    color: #17384D;
    border-color: #A8CCDD;
    border-radius: 5px;
    padding: 9px;
    font-size: 14px;
}
QLabel#cameraViewport {
    background: #09263A;
    color: #BBD9E7;
    border-color: #5D98B3;
    border-radius: 6px;
}
QLabel#previewTitle {
    color: #315F75;
    font-size: 13px;
    font-weight: 800;
}
QPlainTextEdit#logView {
    background: #0D2B40;
    color: #C9E4EF;
    border-color: #4D88A5;
    font-size: 12px;
}
QFrame#sharedLogPanel {
    background: #F7FCFE;
    border: 1px solid #8FBBD0;
    border-radius: 8px;
}
QLabel#sharedLogTitle {
    color: #17384D;
    font-size: 16px;
    font-weight: 800;
}
QLabel#sharedLogCount {
    color: #237EA8;
    font-size: 12px;
    font-weight: 800;
}
QComboBox#logFilter {
    min-height: 22px;
    padding: 4px 8px;
    font-size: 12px;
}
QCheckBox#logFollow {
    color: #315F75;
    font-size: 12px;
}
QPushButton#logToolButton {
    min-height: 24px;
    padding: 4px 9px;
    font-size: 12px;
}
QToolButton#logToggle {
    color: #176D93;
    min-width: 24px;
    min-height: 24px;
    padding: 2px;
}
QToolButton#logToggle:hover {
    background: #DDF2FB;
    border: 1px solid #63B4D4;
    border-radius: 4px;
}
QPlainTextEdit#sharedLogView {
    background: #0D2B40;
    color: #C9E4EF;
    border: 1px solid #4D88A5;
    border-radius: 5px;
    padding: 7px;
    font-family: "DejaVu Sans Mono", "Noto Sans Mono", monospace;
    font-size: 12px;
}
QScrollArea#pageScroll {
    background: transparent;
    border: none;
}
QWidget#pageViewport {
    background: transparent;
}
QScrollBar:vertical {
    background: #D2EAF4;
    width: 10px;
    margin: 2px;
}
QScrollBar::handle:vertical {
    background: #83B8CD;
    min-height: 28px;
    border-radius: 4px;
}
QScrollBar::handle:vertical:hover {
    background: #4E9FC1;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical,
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {
    background: transparent;
    border: none;
}
QLabel#pageKicker[page="camera"] {
    color: #16759F;
}
QLabel#pageTitle[page="camera"] {
    color: #16759F;
}
QLabel#pageKicker[page="radar"] {
    color: #A66B16;
}
QLabel#pageTitle[page="radar"] {
    color: #A66B16;
}
QLabel#pageKicker[page="lidar"] {
    color: #2E7C4C;
}
QLabel#pageTitle[page="lidar"] {
    color: #2E7C4C;
}
QLabel#pageKicker[page="cam_lidar"] {
    color: #16759F;
}
QLabel#pageTitle[page="cam_lidar"] {
    color: #16759F;
}
QLabel {
    background: transparent;
}
"""


def apply_theme(application):
    application.setStyleSheet(APP_STYLESHEET)
