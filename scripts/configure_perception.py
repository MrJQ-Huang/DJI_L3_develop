#!/usr/bin/env python3
"""Select an explicit calibration snapshot and write a local inference profile."""
import argparse
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from calibration_system.perception.calibration import load_session
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--session',type=Path,required=True)
parser.add_argument('--output',type=Path,default=ROOT/'data/perception/local.json')
args=parser.parse_args()
calibration=load_session(args.session)
config={'fusion_enabled':True,'calibration_session':str(Path(calibration.provenance['session_path']).parent),
        'lidar_runtime_dir':str(ROOT/'data/perception/runtime/clouds'),
        'classes':[0,1,2,3,5,7], 'conf':0.30}
args.output.parent.mkdir(parents=True,exist_ok=True)
args.output.write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({'profile':str(args.output),'audit':calibration.audit()},ensure_ascii=False,indent=2))
