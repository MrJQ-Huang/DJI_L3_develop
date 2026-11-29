"""Native read-only browser for a session's captures and parameter history."""
import csv
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import re
from types import SimpleNamespace

from PyQt5.QtCore import QEvent, Qt, QUrl
from PyQt5.QtGui import QDesktopServices
from PyQt5.QtWidgets import (QAbstractItemView, QComboBox, QDialog,
    QDialogButtonBox, QFileDialog, QHBoxLayout, QHeaderView, QLabel, QLineEdit,
    QMessageBox, QPushButton, QTableWidget, QTableWidgetItem, QVBoxLayout)

from .session_catalog import CATEGORY_LABELS, build_catalog, session_title, _safe_path
from ..paths import relocate_document


class CatalogDialog(QDialog):
    """``open_file`` receives an original absolute path string for text/images."""

    def __init__(self, session, open_file, parent=None):
        super().__init__(parent)
        self.session = session
        self.open_file = open_file
        self.entries = []
        self._ready = False
        self._refreshing = False
        self._initial_disk_sha = None
        self.setWindowTitle("数据与参数 · " + session_title(session))
        self.resize(1080, 700)
        self.setMinimumSize(480, 350)
        layout = QVBoxLayout(self)
        hint = QLabel("按类别、相机或关键词查找采集与历史参数；当前登记仅表示会话引用。")
        hint.setObjectName("panelHint")
        hint.setWordWrap(True)
        layout.addWidget(hint)
        filters = QHBoxLayout()
        self.category_filter = QComboBox()
        self.category_filter.addItem("全部类别", "")
        self.camera_filter = QComboBox()
        self.camera_filter.addItem("全部相机 / 雷达", "")
        self.search = QLineEdit()
        self.search.setPlaceholderText("搜索相机、配对、用途、组号或路径")
        filters.addWidget(self.category_filter)
        filters.addWidget(self.camera_filter)
        filters.addWidget(self.search, 1)
        layout.addLayout(filters)
        self.table = QTableWidget(0, 4)
        self.table.setHorizontalHeaderLabels(["类别", "相机 / 配对", "名称与用途", "会话引用"])
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.table.setColumnWidth(0, 140)
        self.table.setColumnWidth(1, 145)
        self.table.setColumnWidth(3, 95)
        self.table.setTextElideMode(Qt.ElideMiddle)
        layout.addWidget(self.table, 1)
        self.path_label = QLabel("选择条目后可查看原始路径")
        self.path_label.setObjectName("panelHint")
        self.path_label.setWordWrap(True)
        self.path_label.setTextFormat(Qt.PlainText)
        self.path_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.path_label)
        self.count_label = QLabel()
        self.count_label.setObjectName("panelHint")
        layout.addWidget(self.count_label)
        buttons = QDialogButtonBox(QDialogButtonBox.Close)
        buttons.button(QDialogButtonBox.Close).setText("关闭")
        self.folder_button = QPushButton("打开所在目录")
        self.folder_button.setEnabled(False)
        self.export_button = QPushButton("导出 CSV 目录索引")
        self.refresh_button = QPushButton("刷新目录")
        self.refresh_button.setToolTip("只读重建目录与当前登记；窗口重新激活时也会刷新")
        buttons.addButton(self.folder_button, QDialogButtonBox.ActionRole)
        buttons.addButton(self.refresh_button, QDialogButtonBox.ActionRole)
        buttons.addButton(self.export_button, QDialogButtonBox.ActionRole)
        layout.addWidget(buttons)
        buttons.rejected.connect(self.reject)
        self.category_filter.currentIndexChanged.connect(self.apply_filters)
        self.camera_filter.currentIndexChanged.connect(self.apply_filters)
        self.search.textChanged.connect(self.apply_filters)
        self.table.itemSelectionChanged.connect(self.selection_changed)
        self.table.cellDoubleClicked.connect(self.open_selected)
        self.folder_button.clicked.connect(self.open_containing_folder)
        self.export_button.clicked.connect(self.export_csv)
        self.refresh_button.clicked.connect(self.refresh_catalog)
        self.refresh_catalog()
        self._ready = True

    def event(self, event):
        if event.type() == QEvent.WindowActivate and getattr(self, "_ready", False):
            self.refresh_catalog()
        return super().event(event)

    @staticmethod
    def _file_signature(path):
        info = path.stat()
        return info.st_ino, info.st_size, info.st_mtime_ns

    def _catalog_snapshot(self):
        """Reload external edits into a private read-only snapshot, never the host."""
        root = Path(self.session.root).resolve()
        path = _safe_path(root, root / "session.json")
        if path is None or not path.is_file():
            raise ValueError("会话文件缺失或越出会话目录")
        before = self._file_signature(path)
        limit = 8 * 1024 * 1024
        if before[1] > limit:
            raise ValueError("会话文件过大，无法确认当前登记")
        with path.open("rb") as stream:
            original = stream.read(limit + 1)
        if len(original) > limit or self._file_signature(path) != before:
            raise ValueError("会话文件正在变化，请稍后刷新")
        disk_sha = hashlib.sha256(original).hexdigest()
        if self._initial_disk_sha is None:
            self._initial_disk_sha = disk_sha
        host_sha = getattr(self.session, "_disk_sha", self._initial_disk_sha)
        if disk_sha == host_sha:
            data = deepcopy(self.session.data)
        else:
            data = relocate_document(path, json.loads(original.decode("utf-8")))
            if not isinstance(data, dict):
                raise ValueError("会话文件不是 JSON 对象")
            for key in ("schema", "cameras", "id"):
                if key in self.session.data and data.get(key) != self.session.data[key]:
                    raise ValueError("会话版本或设备身份发生变化")
        return SimpleNamespace(root=root, data=data), path, before

    def _populate_filters(self, snapshot):
        category, device = self.category_filter.currentData(), self.camera_filter.currentData()
        for combo in (self.category_filter, self.camera_filter):
            combo.blockSignals(True)
        try:
            self.category_filter.clear()
            self.category_filter.addItem("全部类别", "")
            present = {e["category"] for e in self.entries}
            for key, label in CATEGORY_LABELS.items():
                if key in present:
                    self.category_filter.addItem(label, key)
            self.camera_filter.clear()
            self.camera_filter.addItem("全部相机 / 雷达", "")
            cameras = set(re.findall(r"cam(?:10|[1-9])(?!\d)", " ".join(snapshot.data.get("cameras") or {})))
            for entry in self.entries:
                cameras.update(re.findall(r"cam(?:10|[1-9])(?!\d)", entry["device"]))
            for camera in sorted(cameras, key=lambda c: int(c[3:])):
                self.camera_filter.addItem(camera, camera)
            for model in ("AT128", "QT128"):
                self.camera_filter.addItem(model, model)
            self.category_filter.setCurrentIndex(max(0, self.category_filter.findData(category)))
            self.camera_filter.setCurrentIndex(max(0, self.camera_filter.findData(device)))
        finally:
            self.category_filter.blockSignals(False)
            self.camera_filter.blockSignals(False)

    def refresh_catalog(self, *_):
        if self._refreshing:
            return False
        self._refreshing = True
        try:
            snapshot, path, signature = self._catalog_snapshot()
            entries = build_catalog(snapshot)
            if self._file_signature(path) != signature:
                raise ValueError("会话文件在读取目录时发生变化")
            self.entries = entries
            self._populate_filters(snapshot)
            self.setWindowTitle("数据与参数 · " + session_title(snapshot))
            self.apply_filters()
            self.export_button.setEnabled(True)
            return True
        except (OSError, ValueError, TypeError, AttributeError, RuntimeError, RecursionError) as exc:
            # Do not retain stale 'current' flags after a failed disk reload.
            self.entries = []
            self.apply_filters()
            self.export_button.setEnabled(False)
            self.count_label.setText("无法确认当前登记，请刷新或重新打开会话：" + str(exc))
            self.count_label.setToolTip(str(exc))
            return False
        finally:
            self._refreshing = False

    def apply_filters(self, *_):
        selected = self.selected_entry() if hasattr(self, "filtered_entries") else None
        selected_path = selected["path"] if selected else None
        category = self.category_filter.currentData()
        device = self.camera_filter.currentData()
        query = self.search.text().strip().casefold()
        self.filtered_entries = [e for e in self.entries
            if (not category or e["category"] == category)
            and (not device or device in e["device"].split("_"))
            and (not query or query in " ".join(str(v) for v in e.values()).casefold()
                 or query in CATEGORY_LABELS[e["category"]].casefold())]
        self.table.setRowCount(0)
        self.table.setRowCount(len(self.filtered_entries))
        for row, entry in enumerate(self.filtered_entries):
            values = [CATEGORY_LABELS[entry["category"]], entry["device"].replace("_", "-"),
                      entry["label"], "未知" if entry["active"] is None else "当前登记" if entry["active"] else "—"]
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                item.setToolTip(entry["path"])
                item.setData(Qt.UserRole, entry["path"])
                self.table.setItem(row, column, item)
            if entry["path"] == selected_path:
                self.table.selectRow(row)
        self.count_label.setText(f"显示 {len(self.filtered_entries)} / {len(self.entries)} 项 · 双击查看文件或打开采集目录")
        self.selection_changed()

    def selected_entry(self):
        row = self.table.currentRow()
        return self.filtered_entries[row] if 0 <= row < len(self.filtered_entries) else None

    def selection_changed(self):
        entry = self.selected_entry()
        path = entry["path"] if entry else ""
        self.path_label.setText(path or "选择条目后可查看原始路径")
        self.path_label.setToolTip(path)
        self.folder_button.setToolTip(path)
        self.folder_button.setEnabled(entry is not None)

    def _selected_path(self):
        entry = self.selected_entry()
        if entry is None:
            return None
        path = _safe_path(Path(self.session.root).resolve(), entry["path"])
        if path is None or not path.exists():
            raise ValueError("条目已不存在或路径越出当前会话，请重新打开目录索引")
        return path

    def open_selected(self, *_):
        try:
            path = self._selected_path()
            if path is None:
                return
            if path.is_dir():
                QDesktopServices.openUrl(QUrl.fromLocalFile(str(path)))
            elif path.suffix.lower() in (".png", ".jpg", ".jpeg", ".json", ".yaml", ".yml",
                                         ".txt", ".csv", ".md", ".patch", ".xml", ".log"):
                self.open_file(str(path))
            else:
                QDesktopServices.openUrl(QUrl.fromLocalFile(str(path.parent)))
        except (OSError, ValueError, RuntimeError) as exc:
            QMessageBox.warning(self, "无法打开条目", str(exc))

    def open_containing_folder(self):
        try:
            path = self._selected_path()
            if path is not None:
                QDesktopServices.openUrl(QUrl.fromLocalFile(str(path if path.is_dir() else path.parent)))
        except (OSError, ValueError, RuntimeError) as exc:
            QMessageBox.warning(self, "无法打开目录", str(exc))

    def export_csv(self):
        filename, _ = QFileDialog.getSaveFileName(self, "导出当前筛选的目录索引",
            str(Path.home() / "session_catalog.csv"), "CSV 目录索引 (*.csv)")
        if not filename:
            return
        path = Path(filename)
        # Never let exporting an index overwrite any existing archive or input,
        # even if a native file dialog has confirmed an overwrite.
        try:
            with path.open("x", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=["category", "device", "label", "path", "active"])
                writer.writeheader()
                writer.writerows(dict(e, active="unknown" if e["active"] is None else e["active"])
                                 for e in self.filtered_entries)
            self.count_label.setText(f"已导出 {len(self.filtered_entries)} 项：{path}")
            self.count_label.setToolTip(str(path))
        except (OSError, ValueError) as exc:
            QMessageBox.warning(self, "目录索引未导出", str(exc))
