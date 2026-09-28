import ctypes
from types import SimpleNamespace
import unittest

from calibration_system.camera.hikrobot_capture import enumerate_cameras, verify_camera_identity


class GigEInfo(ctypes.Structure):
    _fields_ = [
        ("chModelName", ctypes.c_char * 32),
        ("chSerialNumber", ctypes.c_char * 32),
        ("nCurrentIp", ctypes.c_uint32),
        ("nNetExport", ctypes.c_uint32),
        ("nCurrentSubNetMask", ctypes.c_uint32),
    ]


class SpecialInfo(ctypes.Union):
    _fields_ = [("stGigEInfo", GigEInfo)]


class DeviceInfo(ctypes.Structure):
    _fields_ = [("SpecialInfo", SpecialInfo)]


class HikrobotDeviceIdentityTest(unittest.TestCase):
    def test_enumeration_keeps_each_devices_own_info_after_sdk_buffer_changes(self):
        first, second = DeviceInfo(), DeviceInfo()
        first.SpecialInfo.stGigEInfo.chSerialNumber = b"SERIAL-A"
        second.SpecialInfo.stGigEInfo.chSerialNumber = b"SERIAL-B"
        first.SpecialInfo.stGigEInfo.chModelName = b"MODEL"
        second.SpecialInfo.stGigEInfo.chModelName = b"MODEL"

        def enumerate_devices(_kind, devices):
            devices.nDeviceNum = 2
            devices.pDeviceInfo = [ctypes.addressof(first), ctypes.addressof(second)]
            return 0

        sdk = SimpleNamespace(
            MV_CC_DEVICE_INFO=DeviceInfo,
            MV_CC_DEVICE_INFO_LIST=lambda: SimpleNamespace(),
            MvCamera=SimpleNamespace(MV_CC_EnumDevices=enumerate_devices),
            MV_GIGE_DEVICE=1,
        )
        entries = enumerate_cameras(sdk)
        first.SpecialInfo.stGigEInfo.chSerialNumber = b"OVERWRITTEN"
        second.SpecialInfo.stGigEInfo.chSerialNumber = b"OVERWRITTEN"
        self.assertEqual([entry["serial"] for entry in entries], ["SERIAL-A", "SERIAL-B"])
        self.assertEqual(bytes(entries[0]["device_info"].SpecialInfo.stGigEInfo.chSerialNumber), b"SERIAL-A")

    def test_opened_device_must_match_selected_serial(self):
        sdk = SimpleNamespace(MV_CC_DEVICE_INFO=DeviceInfo)

        class Camera:
            def MV_CC_GetDeviceInfo(self, info):
                info.SpecialInfo.stGigEInfo.chSerialNumber = b"SERIAL-B"
                return 0

        with self.assertRaisesRegex(RuntimeError, "请求 SERIAL-A，实际打开 SERIAL-B"):
            verify_camera_identity(Camera(), sdk, "SERIAL-A")
        verify_camera_identity(Camera(), sdk, "SERIAL-B")


if __name__ == "__main__":
    unittest.main()
