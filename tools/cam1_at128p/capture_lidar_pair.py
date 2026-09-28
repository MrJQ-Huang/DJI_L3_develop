#!/usr/bin/python3
"""One action: one selected-camera PNG and ten seconds of ROS2 point clouds.
Static calibration only; this is not hardware exposure synchronization.
"""
import argparse
import json
import signal
import sqlite3
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
import yaml

HERE = Path(__file__).resolve().parent
try:
    from .camera_identity import LEGACY_CAM1_SERIAL, validate_capture_session
except ImportError:
    from camera_identity import LEGACY_CAM1_SERIAL, validate_capture_session

def bag_state(bag):
    databases = list(bag.glob('*.db3'))
    if not databases:
        return 0, None, None
    try:
        with sqlite3.connect('file:' + str(databases[0]) + '?mode=ro', uri=True, timeout=.2) as db:
            return db.execute('SELECT count(*),min(timestamp),max(timestamp) FROM messages').fetchone()
    except sqlite3.Error:
        return 0, None, None

def capture(root, snapshot=None, serial=LEGACY_CAM1_SERIAL):
    root = Path(root).expanduser().resolve()
    serial = validate_capture_session(root, serial)
    root.mkdir(parents=True, exist_ok=True)
    scene = root / ('scene_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    scene.mkdir(parents=True, exist_ok=False)
    bag = scene/'at128p'
    report = {'status':'INCOMPLETE','camera_serial':serial,
              'topic':'/at128p/lidar_points','static_scene_required':True,
              'hardware_synchronized':False}
    recorder = None
    print(f'采集目录：{scene}\n请保持相机、雷达和板完全静止。', flush=True)
    try:
        with (scene/'rosbag.log').open('w') as log:
            recorder = subprocess.Popen(['ros2','bag','record','--storage','sqlite3',
                '--max-cache-size','0','-o',str(bag),report['topic']],
                stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,
                start_new_session=True)
            deadline = time.monotonic()+15
            while bag_state(bag)[0] == 0:
                if recorder.poll() is not None:
                    raise RuntimeError('录包进程退出，请看 rosbag.log')
                if time.monotonic()>deadline:
                    raise RuntimeError('15 秒未收到点云，已取消：请检查 AT128P')
                time.sleep(.1)
            start = time.monotonic()
            print('已收到点云，开始 10 秒采集；即将自动保存相机原图。',flush=True)
            time.sleep(2)
            if snapshot is not None:
                snapshot(scene/'image.png')
            else:
                with (scene/'camera.log').open('w') as camlog:
                    subprocess.run([sys.executable,str(HERE/'mvs_capture.py'),'snapshot',
                        '--serial',serial,'--output',str(scene/'image.png')],
                        stdout=camlog,stderr=subprocess.STDOUT,check=True,timeout=6)
            while time.monotonic()-start<10:
                if recorder.poll() is not None:
                    raise RuntimeError('录包进程提前退出')
                time.sleep(.1)
            recorder.send_signal(signal.SIGINT)
            recorder.wait(timeout=30)
        count,first,last=bag_state(bag)
        image=json.loads((scene/'image.json').read_text())
        meta=yaml.safe_load((bag/'metadata.yaml').read_text())
        assert meta['rosbag2_bagfile_information']['message_count']==count
        stamp=image['capture_unix_ns']
        report.update(message_count=count,duration_s=(last-first)/1e9 if count else 0,
            image_capture_unix_ns=stamp,image_within_bag_time=bool(count and first<=stamp<=last))
        if count<2 or report['duration_s']<9 or not report['image_within_bag_time']:
            raise RuntimeError('点云不足 9 秒或相机保存不在录包时段内；该组不合格')
        if image['camera_serial']!=serial or image['frame']['lost_packets']:
            raise RuntimeError('相机序列号或丢包检查失败')
        if min(image['frame']['width'],image['frame']['height'])<=0:
            raise RuntimeError('相机图像分辨率无效；求解时仍须匹配所选设备内参分辨率')
        if image['image_stats']['p99']<5:
            raise RuntimeError('照片接近全黑，请检查曝光和镜头')
        report['status']='CAPTURE_OK_NOT_CALIBRATED'
        print(f'保存成功：1 张原图，{count} 帧点云，{report["duration_s"]:.2f} 秒。',flush=True)
    except Exception as exc:
        report['error']=str(exc)
        print(f'采集失败：{exc}\n保留该目录用于排查，不要用于标定。',flush=True)
    finally:
        if recorder is not None and recorder.poll() is None:
            recorder.send_signal(signal.SIGINT)
            try:
                recorder.wait(timeout=15)
            except subprocess.TimeoutExpired:
                recorder.terminate()
                try: recorder.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    recorder.kill();recorder.wait()
        (scene/'capture_result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    return report['status']=='CAPTURE_OK_NOT_CALIBRATED'

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True,
                   help='本轮采集根目录；每组会在其中新建 scene_时间戳')
    p.add_argument('--once',action='store_true')
    p.add_argument('--serial',default=LEGACY_CAM1_SERIAL,
                   help='相机序列号；仅为兼容历史脚本默认 DB2189859，其他相机必须显式指定')
    args=p.parse_args()
    print('请先退出相机 preview / GUI / MVS，保留 AT128P 驱动运行。\n不会移动设备或改变 IP；每组自动新建目录。',flush=True)
    if args.once:
        return 0 if capture(args.root.resolve(),serial=args.serial) else 1
    while True:
        if input('\n板停稳后按 Enter 采一组；输入 q 后 Enter 退出：').strip().lower()=='q':
            return 0
        capture(args.root.resolve(),serial=args.serial)

if __name__=='__main__':
    try: sys.exit(main())
    except (KeyboardInterrupt,EOFError): sys.exit(130)
