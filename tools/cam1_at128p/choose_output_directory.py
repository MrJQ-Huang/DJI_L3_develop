#!/usr/bin/python3
"""Choose or type a save directory, including mounted removable disks."""

import argparse
import os
import sys
from pathlib import Path

from PyQt5.QtCore import QUrl
from PyQt5.QtWidgets import (
    QApplication,
    QDialog,
    QDialogButtonBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QVBoxLayout,
)


def mounted_volumes():
    roots = []
    user = os.environ.get("USER", "")
    for base in (Path("/media") / user, Path("/run/media") / user, Path("/mnt")):
        if not base.is_dir():
            continue
        for item in sorted(base.iterdir()):
            if item.is_dir() and os.path.ismount(item):
                roots.append(item.resolve())
    return list(dict.fromkeys(roots))


def nearest_existing(path):
    path = Path(path).expanduser()
    while not path.exists() and path != path.parent:
        path = path.parent
    return path if path.is_dir() else Path.home()


class DirectoryDialog(QDialog):
    def __init__(self, initial, title):
        super().__init__()
        self.selected = None
        self.volumes = mounted_volumes()
        self.setWindowTitle(title)
        self.resize(820, 190)

        layout = QVBoxLayout(self)
        layout.addWidget(QLabel(
            "输入或浏览本轮采集根目录；可以填写尚未创建的新目录。"
            "每次保存会在其中自动建立 scene_时间戳。"))

        path_row = QHBoxLayout()
        self.path_edit = QLineEdit(str(Path(initial).expanduser()))
        self.path_edit.setMinimumWidth(620)
        browse = QPushButton("浏览…")
        browse.clicked.connect(self.browse)
        path_row.addWidget(self.path_edit, 1)
        path_row.addWidget(browse)
        layout.addLayout(path_row)

        if self.volumes:
            volume_row = QHBoxLayout()
            volume_row.addWidget(QLabel("移动硬盘快捷入口："))
            for volume in self.volumes:
                button = QPushButton(f"{volume.name}  ({volume})")
                button.clicked.connect(
                    lambda _checked=False, value=volume: self.path_edit.setText(str(value)))
                volume_row.addWidget(button)
            volume_row.addStretch(1)
            layout.addLayout(volume_row)

        self.error = QLabel("")
        self.error.setStyleSheet("color: #c62828;")
        layout.addWidget(self.error)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.validate_and_accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def browse(self):
        dialog = QFileDialog(self, "选择本轮采集根目录")
        dialog.setFileMode(QFileDialog.Directory)
        dialog.setOption(QFileDialog.ShowDirsOnly, True)
        dialog.setOption(QFileDialog.DontUseNativeDialog, True)
        dialog.setDirectory(str(nearest_existing(self.path_edit.text())))
        sidebar = [QUrl.fromLocalFile(str(Path.home()))]
        sidebar.extend(QUrl.fromLocalFile(str(path)) for path in self.volumes)
        dialog.setSidebarUrls(sidebar)
        if dialog.exec_() == QDialog.Accepted and dialog.selectedFiles():
            self.path_edit.setText(dialog.selectedFiles()[0])

    def validate_and_accept(self):
        text = self.path_edit.text().strip()
        if not text:
            self.error.setText("保存目录不能为空。")
            return
        selected = Path(text).expanduser()
        if not selected.is_absolute():
            self.error.setText("请输入绝对路径，例如 /media/ybbb/tyb/session_03。")
            return
        parent = nearest_existing(selected)
        if not os.access(parent, os.W_OK | os.X_OK):
            self.error.setText(f"没有写入权限：{parent}")
            return
        self.selected = selected.resolve()
        self.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--initial", type=Path, default=Path.home())
    parser.add_argument(
        "--title",
        default="选择本轮采集根目录",
    )
    args = parser.parse_args()

    app = QApplication(sys.argv[:1])
    dialog = DirectoryDialog(args.initial, args.title)
    if dialog.exec_() != QDialog.Accepted or dialog.selected is None:
        return 1
    print(dialog.selected, flush=True)
    app.quit()
    return 0


if __name__ == "__main__":
    sys.exit(main())
