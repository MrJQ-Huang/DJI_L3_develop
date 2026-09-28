#!/usr/bin/env python3
"""Show a Hikrobot camera live; Space saves the current full resolution frame."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
import threading
import queue

import cv2
import numpy as np

from mvs_capture import DEFAULT_MVS, camera_metadata, check, enumerate_cameras, grab_frame, load_sdk, select_camera
from at128p_driver import AT128PDriver, DEFAULT_START_SCRIPT
from camera_identity import LEGACY_CAM1_SERIAL, validate_capture_session


HERE = Path(__file__).resolve().parent


def choose_output_directory(initial):
    """Use a separate Qt process so the picker cannot interfere with OpenCV's UI."""
    result = subprocess.run(
        [sys.executable, str(HERE / "choose_output_directory.py"),
         "--initial", str(initial)],
        text=True, capture_output=True,
    )
    if result.returncode != 0:
        return None
    selected = result.stdout.strip().splitlines()
    return Path(selected[-1]).resolve() if selected else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", help="camera serial number; paired-record defaults to legacy DB2189859")
    parser.add_argument("--intrinsics", type=Path, help="matching camera intrinsics, passed to the offline solver window")
    parser.add_argument("--paired-record", action="store_true", help="Space saves one image and a 10-second AT128P bag in a new scene directory")
    parser.add_argument("--auto-start-lidar", action="store_true",
                        help="start AT128P driver if the point-cloud topic is not already live")
    parser.add_argument("--lidar-start-script", type=Path, default=DEFAULT_START_SCRIPT)
    parser.add_argument("--output-dir", type=Path,
                        help="save root; each paired capture creates a scene_timestamp directory")
    parser.add_argument("--choose-output-dir", action="store_true",
                        help="open a folder picker before connecting to the camera")
    parser.add_argument("--mvs-root", type=Path, default=DEFAULT_MVS)
    parser.add_argument("--window-width", type=int, default=1100)
    parser.add_argument("--preview-height", type=int, default=680,
                        help="maximum displayed image height; saved PNG keeps native resolution")
    args = parser.parse_args()
    if args.window_width < 320:
        parser.error("--window-width must be at least 320")
    if args.preview_height < 240:
        parser.error("--preview-height must be at least 240")
    initial_output = (args.output_dir.expanduser().resolve() if args.output_dir
                      else Path.home())
    if args.choose_output_dir or args.output_dir is None:
        output = choose_output_directory(initial_output)
        if output is None:
            print("未选择保存目录，采集程序已退出。", flush=True)
            return 0
    else:
        output = initial_output
    output.mkdir(parents=True, exist_ok=True)
    if not args.paired_record and any(output.iterdir()):
        raise RuntimeError(f"Output directory is not empty: {output}")

    worker = None
    fast_calib_window = None
    requests = queue.Queue()
    pair_status = {"text": "READY: SPACE = image + 10s LiDAR", "choose_dir": False,
                   "fast_calib": False, "preview_width": 0}
    def snapshot_request(path):
        event = threading.Event()
        request = {"path": path, "event": event, "error": None}
        requests.put(request)
        if not event.wait(5):
            raise RuntimeError("Preview did not provide a valid camera frame within 5 seconds")
        if request["error"]:
            raise RuntimeError(request["error"])

    def record_pair():
        from capture_lidar_pair import capture
        pair_status["text"] = "RECORDING: keep board and sensors STILL"
        try:
            ok = capture(output, snapshot=snapshot_request, serial=selected["serial"])
            pair_status["text"] = "SAVED: move board, SPACE for next" if ok else "FAILED: see terminal; SPACE to retry"
        except Exception as exc:
            pair_status["text"] = "FAILED: " + str(exc)
            print(pair_status["text"], flush=True)

    sdk = load_sdk(args.mvs_root)
    check(sdk.MvCamera.MV_CC_Initialize(), "initialize MVS")
    cam = None
    lidar_driver = None
    opened = False
    grabbing = False
    original_trigger_mode = None
    try:
        cameras = enumerate_cameras(sdk)
        if not cameras:
            raise RuntimeError("No GigE camera found")
        selected = select_camera(cameras, args.serial or (LEGACY_CAM1_SERIAL if args.paired_record else None))
        if args.paired_record:
            validate_capture_session(output, selected["serial"])
        if args.paired_record and args.auto_start_lidar:
            lidar_driver = AT128PDriver(output, args.lidar_start_script)
            state = lidar_driver.ensure_ready()
            pair_status["text"] = (
                "READY: LiDAR auto-started; SPACE to record" if state == "started"
                else "READY: using existing LiDAR driver; SPACE to record")
        print(f"Selected {selected['model']} serial={selected['serial']} "
              f"ip={selected['ip']} host={selected['host_interface_ip']}", flush=True)
        cam = sdk.MvCamera()
        check(cam.MV_CC_CreateHandle(selected["device_info"]), "create camera handle")
        check(cam.MV_CC_OpenDevice(sdk.MV_ACCESS_Exclusive, 0), "open camera")
        opened = True
        trigger = sdk.MVCC_ENUMVALUE()
        if cam.MV_CC_GetEnumValue("TriggerMode", trigger) == 0:
            original_trigger_mode = int(trigger.nCurValue)
        check(cam.MV_CC_SetEnumValue("TriggerMode", sdk.MV_TRIGGER_MODE_OFF), "disable trigger")
        gain_auto = sdk.MVCC_ENUMVALUE()
        if cam.MV_CC_GetEnumValue("GainAuto", gain_auto) == 0 and gain_auto.nCurValue != 0:
            check(cam.MV_CC_SetEnumValue("GainAuto", 0), "disable automatic gain for slider")
        gain_range = sdk.MVCC_FLOATVALUE()
        check(cam.MV_CC_GetFloatValue("Gain", gain_range), "get gain range")
        gain_min = float(gain_range.fMin)
        gain_max = float(gain_range.fMax)
        gain_step = 0.1
        slider_max = max(1, int((gain_max - gain_min) / gain_step))
        gain_state = {"actual": float(gain_range.fCurValue), "pending": None,
                      "ready": False, "last_logged": float(gain_range.fCurValue)}

        def on_gain_slider(position):
            if gain_state["ready"]:
                gain_state["pending"] = position

        settings = camera_metadata(cam, sdk)
        print("Settings:", json.dumps(settings, ensure_ascii=False), flush=True)
        check(cam.MV_CC_StartGrabbing(), "start grabbing")
        grabbing = True
        cv2.namedWindow("Hikrobot live preview", cv2.WINDOW_NORMAL)
        cv2.moveWindow("Hikrobot live preview", 40, 60)

        def on_mouse(event, x, y, _flags, _param):
            if event != cv2.EVENT_LBUTTONUP or y > 38:
                return
            width = pair_status["preview_width"]
            if x >= max(0, width - 175):
                pair_status["choose_dir"] = True
            elif args.paired_record and x >= max(0, width - 355):
                pair_status["fast_calib"] = True

        cv2.setMouseCallback("Hikrobot live preview", on_mouse)
        start_position = int(round((gain_state["actual"] - gain_min) / gain_step))
        start_position = max(0, min(slider_max, start_position))
        cv2.createTrackbar("Gain x0.1", "Hikrobot live preview", start_position,
                           slider_max, on_gain_slider)
        gain_state["ready"] = True
        print(f"Gain slider ready: {gain_min:.2f} to {gain_max:.2f}; "
              "Space saves frame; q or Esc exits.", flush=True)
        count = 0
        last_save = 0.0
        window_fitted = False
        window_seen_visible = False
        while True:
            pending = gain_state["pending"]
            if pending is not None:
                gain_state["pending"] = None
                requested = min(gain_max, gain_min + pending * gain_step)
                result = cam.MV_CC_SetFloatValue("Gain", requested)
                if result == 0:
                    actual = sdk.MVCC_FLOATVALUE()
                    if cam.MV_CC_GetFloatValue("Gain", actual) == 0:
                        gain_state["actual"] = float(actual.fCurValue)
                        settings["Gain"] = gain_state["actual"]
                        if abs(gain_state["actual"] - gain_state["last_logged"]) >= .5:
                            print(f"Gain set to {gain_state['actual']:.3f}", flush=True)
                            gain_state["last_logged"] = gain_state["actual"]
                else:
                    print(f"WARNING: gain change failed: 0x{result:08x}", flush=True)
            try:
                bgr, frame_info = grab_frame(cam, sdk, 1000)
            except RuntimeError as exc:
                print(exc, flush=True)
                continue
            if frame_info["lost_packets"]:
                print(f"Discarding frame {frame_info['frame_number']}: lost packets", flush=True)
                continue
            if args.paired_record:
                try:
                    request = requests.get_nowait()
                except queue.Empty:
                    request = None
                if request is not None:
                    try:
                        stamp = time.time_ns()
                        if not cv2.imwrite(str(request['path']), bgr):
                            raise RuntimeError('Image save failed')
                        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                        metadata = {
                            'camera_model': selected['model'], 'camera_serial': selected['serial'],
                            'camera_ip': selected['ip'], 'host_interface_ip': selected['host_interface_ip'],
                            'settings': camera_metadata(cam, sdk), 'frame': frame_info,
                            'image_stats': {'p99': float(np.percentile(gray,99)), 'mean':float(gray.mean())},
                            'capture_unix_ns': stamp, 'conversion': 'MVS RGB8 then OpenCV BGR8',
                            'timestamp_note': 'Host frame handling time, not synchronized exposure time'}
                        request['path'].with_suffix('.json').write_text(json.dumps(metadata,indent=2))
                        count += 1
                    except Exception as exc:
                        request['error'] = str(exc)
                    finally:
                        request['event'].set()
            scale = min(1.0, args.window_width / bgr.shape[1],
                        args.preview_height / bgr.shape[0])
            preview = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            label = (f"{selected['model']}  {bgr.shape[1]}x{bgr.shape[0]}  "
                     f"Gain {gain_state['actual']:.2f}  saved {count}  SPACE save | Q exit")
            if args.paired_record:
                label = pair_status['text']
            pair_status["preview_width"] = preview.shape[1]
            cv2.rectangle(preview, (0, 0), (preview.shape[1], 66), (0, 0, 0), -1)
            button_left = max(0, preview.shape[1] - 175)
            if args.paired_record:
                fast_button_left = max(0, preview.shape[1] - 355)
                cv2.rectangle(preview, (fast_button_left, 3), (button_left - 5, 35),
                              (92, 63, 30), -1)
                cv2.putText(preview, "FAST-CALIB [F]", (fast_button_left + 9, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.rectangle(preview, (button_left, 3), (preview.shape[1] - 4, 35),
                          (75, 75, 75), -1)
            cv2.putText(preview, "SELECT DIR [D]", (button_left + 10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(preview, label, (10, 27), cv2.FONT_HERSHEY_SIMPLEX, .55,
                        (0, 255, 0), 1, cv2.LINE_AA)
            path_text = str(output)
            if len(path_text) > 105:
                path_text = "..." + path_text[-102:]
            cv2.putText(preview, "Save root: " + path_text, (10, 55),
                        cv2.FONT_HERSHEY_SIMPLEX, .40, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow("Hikrobot live preview", preview)
            if not window_fitted:
                cv2.resizeWindow("Hikrobot live preview", preview.shape[1] + 20,
                                 preview.shape[0] + 75)
                cv2.moveWindow("Hikrobot live preview", 40, 60)
                window_fitted = True
            key = cv2.waitKey(1) & 255
            try:
                window_visible = cv2.getWindowProperty(
                    "Hikrobot live preview", cv2.WND_PROP_VISIBLE) >= 1
            except cv2.error:
                window_visible = False
            if window_visible:
                window_seen_visible = True
            if window_seen_visible and not window_visible:
                print("检测到预览窗口关闭，正在清理相机和雷达进程…", flush=True)
                break
            choose_requested = key in (ord("d"), ord("D")) or pair_status["choose_dir"]
            pair_status["choose_dir"] = False
            if choose_requested:
                if worker is not None and worker.is_alive():
                    pair_status["text"] = "RECORDING: cannot change save root"
                    print("当前正在采集，完成后才能更换保存目录。", flush=True)
                else:
                    selected_output = choose_output_directory(output)
                    if selected_output is not None:
                        selected_output.mkdir(parents=True, exist_ok=True)
                        if not args.paired_record and any(selected_output.iterdir()):
                            print(f"未切换：普通预览保存目录必须为空：{selected_output}", flush=True)
                        else:
                            output = selected_output
                            pair_status["text"] = "READY: save root changed; SPACE to record"
                            print(f"保存根目录已切换为：{output}", flush=True)
                continue
            fast_requested = key in (ord("f"), ord("F")) or pair_status["fast_calib"]
            pair_status["fast_calib"] = False
            if fast_requested and args.paired_record:
                if worker is not None and worker.is_alive():
                    pair_status["text"] = "RECORDING: finish capture before calibration"
                    print("当前正在采集，完成后才能打开 FAST-Calib。", flush=True)
                elif fast_calib_window is not None and fast_calib_window.poll() is None:
                    pair_status["text"] = "FAST-Calib window is already open"
                    print("FAST-Calib 求解窗口已经打开。", flush=True)
                else:
                    solver_command = ["/usr/bin/python3", str(HERE / "fast_calib_gui.py"),
                                      "--session", str(output), "--serial", selected["serial"]]
                    if args.intrinsics:
                        solver_command.extend(["--intrinsics", str(args.intrinsics.expanduser().resolve())])
                    fast_calib_window = subprocess.Popen(
                        solver_command,
                        start_new_session=True,
                    )
                    pair_status["text"] = "FAST-Calib window opened; capture remains available"
                    print(f"已打开 FAST-Calib 求解窗口，会话：{output}", flush=True)
                continue
            if key in (ord("q"), 27):
                if worker is not None and worker.is_alive():
                    print('Recording is active. Wait for SAVED/FAILED before quitting.',flush=True)
                    continue
                break
            if key != 32 or time.monotonic() - last_save < .4:
                continue
            if args.paired_record:
                if worker is None or not worker.is_alive():
                    worker = threading.Thread(target=record_pair)
                    worker.start()
                    last_save = time.monotonic()
                continue
            count += 1
            filename = f"frame_{count:04d}.png"
            image_path = output / filename
            if not cv2.imwrite(str(image_path), bgr):
                raise RuntimeError(f"Failed to save {image_path}")
            intensity = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            metadata = {
                "camera_model": selected["model"], "camera_serial": selected["serial"],
                "camera_ip": selected["ip"], "host_interface_ip": selected["host_interface_ip"],
                "sdk_version": f"0x{sdk.MvCamera.MV_CC_GetSDKVersion():08x}",
                "settings": camera_metadata(cam, sdk), "frame": frame_info,
                "image_stats": {"mean": float(np.mean(intensity)),
                                "min": int(intensity.min()), "max": int(intensity.max())},
                "conversion": "MVS RGB8 then OpenCV BGR8", "capture_unix_ns": time.time_ns(),
            }
            image_path.with_suffix(".json").write_text(json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8")
            last_save = time.monotonic()
            print(f"Saved {image_path}", flush=True)
        print(f"Preview closed; saved {count} frame(s) in {output}", flush=True)
        return 0
    finally:
        if worker is not None and worker.is_alive():
            print('Waiting for recorder cleanup...',flush=True)
            worker.join()
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
        if cam is not None:
            if grabbing:
                cam.MV_CC_StopGrabbing()
            if opened:
                if original_trigger_mode is not None:
                    restore = cam.MV_CC_SetEnumValue("TriggerMode", original_trigger_mode)
                    if restore != 0:
                        print(f"WARNING: could not restore TriggerMode: 0x{restore:08x}", file=sys.stderr)
                cam.MV_CC_CloseDevice()
            cam.MV_CC_DestroyHandle()
        sdk.MvCamera.MV_CC_Finalize()
        if lidar_driver is not None:
            lidar_driver.stop()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("Preview stopped.", file=sys.stderr)
        sys.exit(0)
    except (RuntimeError, cv2.error) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
