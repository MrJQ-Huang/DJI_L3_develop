"""Read device identities off the GUI thread, without opening any camera."""
from PyQt5.QtCore import QThread


class CameraDiscoveryTask(QThread):
    def __init__(self, sdk, enumerate_devices, parent=None):
        super().__init__(parent)
        self.sdk = sdk
        self.enumerate_devices = enumerate_devices
        self.devices = []
        self.error = ""

    def run(self):
        try:
            self.devices = list(self.enumerate_devices(self.sdk))
        except Exception as exc:
            self.error = str(exc)
