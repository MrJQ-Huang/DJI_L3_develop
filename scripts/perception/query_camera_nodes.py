#!/usr/bin/env python3
"""Read camera geometry nodes without setting features or starting acquisition.

Run with the GUI container's Python from /workspace; never use snapshot startup
helpers, which can set gain and trigger features.
"""
import argparse
import ctypes
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from calibration_system.integrated_calibration.camera.hikrobot_capture import (
    check, enumerate_cameras, load_sdk, select_camera,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    sdk = load_sdk('/opt/MVS')
    import MvErrorDefine_const as errors
    names = {v: k for k, v in vars(errors).items()
             if k.startswith('MV_') and isinstance(v, int)}

    def result(code, value=None):
        code = int(code) & 0xffffffff
        return {'return_code': code, 'return_hex': f'0x{code:08x}',
                'error_name': names.get(code, 'MV_OK' if code == 0 else None),
                'value': value if code == 0 else None}

    report = {'serial': args.serial, 'queried_unix_ns': time.time_ns(),
              'acquisition_started': False, 'feature_set_calls': 0, 'nodes': {}}
    initialized = created = opened = False
    cam = None
    started = time.monotonic()
    try:
        check(sdk.MvCamera.MV_CC_Initialize(), 'initialize')
        initialized = True
        cameras = enumerate_cameras(sdk)
        report['enumerated_count'] = len(cameras)
        selected = select_camera(cameras, serial=args.serial)
        report['camera'] = {k: v for k, v in selected.items() if k != 'device_info'}
        report['sdk_version'] = f'0x{sdk.MvCamera.MV_CC_GetSDKVersion():08x}'
        cam = sdk.MvCamera()
        check(cam.MV_CC_CreateHandle(selected['device_info']), 'create handle')
        created = True
        code = cam.MV_CC_OpenDevice(sdk.MV_ACCESS_Exclusive, 0)
        report['open'] = result(code)
        check(code, 'open camera')
        opened = True
        for key in ('ReverseX', 'ReverseY', 'BinningHorizontal', 'BinningVertical',
                    'DecimationHorizontal', 'DecimationVertical',
                    'Width', 'Height', 'OffsetX', 'OffsetY'):
            node = {}
            for method, label in (('MV_XML_GetNodeInterfaceType', 'interface_type'),
                                  ('MV_XML_GetNodeAccessMode', 'access_mode')):
                item = ctypes.c_uint()
                code = getattr(cam, method)(key, item)
                node[label] = result(code, item.value)
            if key.startswith('Reverse'):
                item = ctypes.c_bool()
                code = cam.MV_CC_GetBoolValue(key, item)
                node['bool'] = result(code, bool(item.value))
                node['read_supported'] = code == 0
            else:
                item = sdk.MVCC_INTVALUE_EX()
                code = cam.MV_CC_GetIntValueEx(key, item)
                node['int'] = result(code, int(item.nCurValue))
                if code == 0:
                    node['int'].update(min=int(item.nMin), max=int(item.nMax), inc=int(item.nInc))
                if key.startswith(('Binning', 'Decimation')):
                    enum = sdk.MVCC_ENUMVALUE()
                    code = cam.MV_CC_GetEnumValue(key, enum)
                    node['enum'] = result(code, int(enum.nCurValue))
                    if code == 0:
                        node['enum']['supported_values'] = list(enum.nSupportValue[:enum.nSupportedNum])
                node['read_supported'] = any(node[t]['return_code'] == 0 for t in ('int', 'enum') if t in node)
            report['nodes'][key] = node
    except Exception as exc:
        report['error'] = str(exc)
    finally:
        if opened:
            report['close'] = result(cam.MV_CC_CloseDevice())
        if created:
            report['destroy'] = result(cam.MV_CC_DestroyHandle())
        if initialized:
            report['finalize'] = result(sdk.MvCamera.MV_CC_Finalize())
        report['elapsed_s'] = round(time.monotonic() - started, 3)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        print(json.dumps(report, ensure_ascii=False, indent=2))
    return int('error' in report or any(report.get(k, {}).get('return_code', 0) != 0
                                      for k in ('close', 'destroy', 'finalize')))


if __name__ == '__main__':
    raise SystemExit(main())
