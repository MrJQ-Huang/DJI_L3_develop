"""Refresh generated sources from an exact FAST-Calib checkout."""
import argparse
from pathlib import Path
import re, hashlib, json
from source_adaptations import adapt_multi_scene, adapt_lidar_detect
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
    if rel == 'src/multi_scene.cpp':
        text = adapt_multi_scene(text)
    elif rel == 'src/lidar_detect.hpp':
        text = adapt_lidar_detect(text)
    (out/Path(rel).name).write_text(text)
    manifest[rel]=hashlib.sha256(original.encode()).hexdigest()
manifest['local_adaptations'] = {
    'src/multi_scene.cpp': 'Opt-in use_all_training_records; legacy last-three default and weighted SVD math retained.',
    'src/lidar_detect.hpp': 'Optional QT boundary features, residual duplicate-circle suppression and opt-in orthonormal plane alignment; four-hole geometry checks unchanged.'}
manifest['generated_sha256'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                for p in out.iterdir() if p.suffix in ('.h', '.hpp', '.cpp')}
manifest['adapter_support_sha256'] = {'plane_alignment.hpp': hashlib.sha256((root / 'plane_alignment.hpp').read_bytes()).hexdigest()}
(out/'manifest.json').write_text(json.dumps(manifest,indent=2))
