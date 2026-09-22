"""Refresh generated sources from an exact FAST-Calib checkout."""
import argparse
from pathlib import Path
import re, hashlib, json
root=Path(__file__).resolve().parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--upstream',type=Path,required=True,
                    help='FAST-Calib checkout at commit 1018ecfdf9deda51b91a8a11bd11972a0b159008')
args=parser.parse_args()
up=args.upstream.expanduser().resolve()
commit=__import__('subprocess').check_output(['git','-C',str(up),'rev-parse','HEAD'],text=True).strip()
if commit != '1018ecfdf9deda51b91a8a11bd11972a0b159008':
    raise SystemExit(f'Unexpected FAST-Calib commit: {commit}')
out=root/'generated';out.mkdir(exist_ok=True)
manifest={'upstream_commit':commit}
for rel in ['include/common_lib.h','include/color.h','src/qr_detect.hpp','src/lidar_detect.hpp','src/multi_scene.cpp']:
    text=(up/rel).read_text()
    original=text
    text=re.sub(r'^#include [<"](?:ros/|sensor_msgs/|geometry_msgs/|pcl_ros/|pcl_conversions/|tf/|cv_bridge/|image_geometry/|message_filters/|data_preprocess.hpp)[^\n]*\n','',text,flags=re.M)
    text='#include "offline_ros.hpp"\n'+text
    text='\n'.join(line.rstrip() for line in text.splitlines())+'\n'
    (out/Path(rel).name).write_text(text)
    manifest[rel]=hashlib.sha256(original.encode()).hexdigest()
(out/'manifest.json').write_text(json.dumps(manifest,indent=2))
