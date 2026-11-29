"""Camera acquisition workers and reversible stream configuration."""

from ctypes import c_bool
from itertools import count
from threading import Event, Lock
import time

from PyQt5.QtCore import QThread, pyqtSignal

from calibration_system.integrated_calibration.camera.bindings import CAMERA_POSITIONS
from calibration_system.integrated_calibration.camera.frames import FrameSnapshot, LatestFrame
from calibration_system.integrated_calibration.camera.hikrobot_capture import (
    camera_metadata, check, grab_frame, verify_camera_identity, configure_startup_gain)

DUAL_PREVIEW_FPS = 30.0
CAMERA_PACKET_DELAY_TICKS = 400
GEOMETRY_RETRY_INTERVAL_S = 1.0
# These are the required raw-geometry fields checked by PerceptionBridge.
_REQUIRED_GEOMETRY = ("OffsetX", "OffsetY", "ReverseX", "ReverseY",
                      "BinningHorizontal", "BinningVertical",
                      "DecimationHorizontal", "DecimationVertical")
_GENERATIONS = count(1)


def frame_rate_state(camera, sdk):
    enabled = c_bool()
    if camera.MV_CC_GetBoolValue("AcquisitionFrameRateEnable", enabled) != 0:
        mode = sdk.MVCC_ENUMVALUE()
        check(camera.MV_CC_GetEnumValue("AcquisitionFrameRateMode", mode), "read frame rate mode")
        enabled.value = bool(mode.nCurValue)
    value = sdk.MVCC_FLOATVALUE()
    check(camera.MV_CC_GetFloatValue("AcquisitionFrameRate", value), "read frame rate")
    return bool(enabled.value), float(value.fCurValue)


def set_frame_rate_state(camera, enabled, fps):
    use_bool = camera.MV_CC_SetBoolValue("AcquisitionFrameRateEnable", True) == 0
    if not use_bool:
        check(camera.MV_CC_SetEnumValue("AcquisitionFrameRateMode", 1), "enable frame rate control")
    check(camera.MV_CC_SetFloatValue("AcquisitionFrameRate", float(fps)), "set frame rate")
    check(camera.MV_CC_SetBoolValue("AcquisitionFrameRateEnable", bool(enabled)) if use_bool else
          camera.MV_CC_SetEnumValue("AcquisitionFrameRateMode", int(enabled)), "restore frame rate mode")


def configure_packet_pacing(camera, sdk):
    delay = sdk.MVCC_INTVALUE_EX()
    check(camera.MV_CC_GetIntValueEx("GevSCPD", delay), "read packet delay")
    # Verified on the six installed cameras; their timestamp clocks differ,
    # so timestamp frequency is not a reliable packet-delay conversion.
    target = CAMERA_PACKET_DELAY_TICKS
    target = max(int(delay.nMin), min(int(delay.nMax), target))
    check(camera.MV_CC_SetIntValueEx("GevSCPD", target), "pace GigE packets")
    return int(delay.nCurValue), target


def restore_packet_pacing(camera, original_ticks):
    check(camera.MV_CC_SetIntValueEx("GevSCPD", int(original_ticks)), "restore GigE packet delay")


class CameraWorker(QThread):
    """The only owner of one SDK handle, from creation through destruction.

    Public methods only touch locked snapshots/commands. No SDK handle escapes
    run(). Repeated control requests coalesce by kind, so both queues are bounded.
    """

    stream_started = pyqtSignal(str)
    stream_error = pyqtSignal(str, str)
    gain_changed = pyqtSignal(str, float, float, bool)

    def __init__(self, sdk, selected, parent=None, *, preview_fps=None):
        super().__init__(parent)
        self.sdk = sdk
        self.selected = selected
        self.serial = selected["serial"]
        self.generation = next(_GENERATIONS)
        self.active = False
        self._frames = LatestFrame()
        self._stop = Event()
        self._lock = Lock()
        self._commands = {}
        self._settings = {}
        self._next_geometry_retry = 0.0
        self._gain = (0.0, 1.0, 0.0)
        self._stats = dict(frames=0, incomplete=0, lost_packets=0, read_errors=0)
        self._preview_fps = preview_fps
        self._original_rate = self._original_delay = None
        self._grabbing = False

    def latest_frame(self):
        return None if self._stop.is_set() else self._frames.read()

    @property
    def stopping(self):
        return self._stop.is_set()

    def settings(self):
        with self._lock:
            return dict(self._settings)

    def gain(self):
        with self._lock:
            return self._gain

    def stats(self):
        with self._lock:
            return dict(self._stats)

    def _request(self, kind, value):
        with self._lock:
            if not self._stop.is_set():
                self._commands[kind] = value

    def request_gain(self, value, preserve_input=False):
        self._request("gain", (float(value), bool(preserve_input)))

    def request_metadata(self):
        self._request("metadata", True)

    def request_preview_rate(self, fps):
        self._request("rate", fps)

    def request_stop(self):
        self._stop.set()
        self._frames.clear()
        with self._lock:
            self._commands.clear()

    def _read_settings(self, camera):
        gain = self.sdk.MVCC_FLOATVALUE()
        check(camera.MV_CC_GetFloatValue("Gain", gain), "read gain")
        settings = camera_metadata(camera, self.sdk)
        with self._lock:
            self._settings = settings
            self._gain = float(gain.fMin), float(gain.fMax), float(gain.fCurValue)
        self._next_geometry_retry = time.monotonic() + GEOMETRY_RETRY_INTERVAL_S

    def _retry_missing_geometry(self, camera):
        # Called only by the SDK owner. Never infer defaults for failed reads;
        # incomplete snapshots keep range blocked until a later read succeeds.
        if (self._stop.is_set() or time.monotonic() < self._next_geometry_retry
                or all(key in self._settings for key in _REQUIRED_GEOMETRY)):
            return
        try:
            self._read_settings(camera)
        except (RuntimeError, OSError):
            # A transient gain/transport failure must not end frame capture.
            pass
        finally:
            self._next_geometry_retry = time.monotonic() + GEOMETRY_RETRY_INTERVAL_S

    def _set_rate(self, camera, fps):
        if fps is not None:
            # Save both originals before making either write; partial failure
            # must still restore the device's original configuration.
            if self._original_rate is None:
                self._original_rate = frame_rate_state(camera, self.sdk)
            if self._original_delay is None:
                delay = self.sdk.MVCC_INTVALUE_EX()
                check(camera.MV_CC_GetIntValueEx("GevSCPD", delay), "read packet delay")
                self._original_delay = int(delay.nCurValue)
            set_frame_rate_state(camera, True, fps)
            configure_packet_pacing(camera, self.sdk)
        else:
            if self._original_rate is not None:
                set_frame_rate_state(camera, *self._original_rate)
            if self._original_delay is not None:
                restore_packet_pacing(camera, self._original_delay)
        self._preview_fps = fps

    def _process_commands(self, camera):
        with self._lock:
            commands, self._commands = self._commands, {}
        for kind, value in commands.items():
            if self._stop.is_set():
                return
            if kind == "rate":
                check(camera.MV_CC_StopGrabbing(), "stop for frame rate change")
                self._grabbing = False
                self._set_rate(camera, value)
                check(camera.MV_CC_StartGrabbing(), "restart after frame rate change")
                self._grabbing = True
            elif kind == "gain":
                requested, preserve = value
                try:
                    check(camera.MV_CC_SetFloatValue("Gain", requested), "set gain")
                    self._read_settings(camera)
                    self.gain_changed.emit(self.serial, requested, self.gain()[2], preserve)
                except (RuntimeError, OSError) as exc:
                    self.stream_error.emit(self.serial, str(exc))
            elif kind == "metadata":
                self._read_settings(camera)

    def run(self):
        camera = None
        created = opened = False
        original_trigger = None
        try:
            if self._stop.is_set():
                return
            camera = self.sdk.MvCamera()
            check(camera.MV_CC_CreateHandle(self.selected["device_info"]), "create camera handle")
            created = True
            check(camera.MV_CC_OpenDevice(self.sdk.MV_ACCESS_Exclusive, 0), "open camera")
            opened = True
            verify_camera_identity(camera, self.sdk, self.serial)
            configure_startup_gain(camera, self.sdk, self.selected["model"])
            trigger = self.sdk.MVCC_ENUMVALUE()
            if camera.MV_CC_GetEnumValue("TriggerMode", trigger) == 0:
                original_trigger = int(trigger.nCurValue)
            check(camera.MV_CC_SetEnumValue("TriggerMode", self.sdk.MV_TRIGGER_MODE_OFF),
                  "disable trigger")
            automatic = self.sdk.MVCC_ENUMVALUE()
            if camera.MV_CC_GetEnumValue("GainAuto", automatic) == 0 and automatic.nCurValue:
                check(camera.MV_CC_SetEnumValue("GainAuto", 0), "disable automatic gain")
            if self._preview_fps is not None:
                self._set_rate(camera, self._preview_fps)
            self._read_settings(camera)
            if self._stop.is_set():
                return
            check(camera.MV_CC_StartGrabbing(), "start grabbing")
            self._grabbing = True
            self.active = True
            self.stream_started.emit(self.serial)
            while not self._stop.is_set():
                started = time.monotonic()
                self._process_commands(camera)
                self._retry_missing_geometry(camera)
                if self._stop.is_set():
                    break
                try:
                    frame, info = grab_frame(camera, self.sdk, 100, with_receive_time=True)
                except RuntimeError:
                    with self._lock:
                        self._stats["read_errors"] += 1
                else:
                    with self._lock:
                        self._stats["frames"] += 1
                        self._stats["lost_packets"] += info["lost_packets"]
                        self._stats["incomplete"] += int(bool(info["lost_packets"]))
                    if not info["lost_packets"] and not self._stop.is_set():
                        settings = self.settings()
                        if settings.get("ExposureAuto", 0):
                            exposure = self.sdk.MVCC_FLOATVALUE()
                            if camera.MV_CC_GetFloatValue("ExposureTime", exposure) == 0:
                                settings["ExposureTime"] = float(exposure.fCurValue)
                        frame.setflags(write=False)
                        self._frames.publish(FrameSnapshot(
                            self.serial, self.generation, frame, info,
                            info["host_receive_unix_ns"], info["host_receive_monotonic"],
                            settings))
                # Preserve the old 50-ms primary/FAST-Calib polling and the
                # existing 30/10-fps paced background/dual-preview policy.
                period = 1.0 / self._preview_fps if self._preview_fps else 0.05
                self._stop.wait(max(0.0, period - (time.monotonic() - started)))
        except Exception as exc:
            if not self._stop.is_set():
                self.stream_error.emit(self.serial, str(exc))
        finally:
            self.active = False
            self._frames.clear()
            operations = []
            if self._grabbing:
                operations.append(lambda: check(camera.MV_CC_StopGrabbing(), "stop grabbing"))
            if opened:
                if self._original_rate is not None:
                    operations.append(lambda: set_frame_rate_state(camera, *self._original_rate))
                if self._original_delay is not None:
                    operations.append(lambda: restore_packet_pacing(camera, self._original_delay))
                if original_trigger is not None:
                    operations.append(lambda: check(camera.MV_CC_SetEnumValue(
                        "TriggerMode", original_trigger), "restore trigger"))
                operations.append(lambda: check(camera.MV_CC_CloseDevice(), "close camera"))
            if created:
                operations.append(lambda: check(camera.MV_CC_DestroyHandle(), "destroy handle"))
            for operation in operations:
                try:
                    operation()
                except Exception as exc:
                    self.stream_error.emit(self.serial, f"Camera cleanup: {exc}")


class PreviewCameraWorker(CameraWorker):
    def __init__(self, sdk, selected, parent=None):
        fps = DUAL_PREVIEW_FPS if selected["serial"] in CAMERA_POSITIONS else 10.0
        super().__init__(sdk, selected, parent, preview_fps=fps)
