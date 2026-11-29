#!/usr/bin/env python3
"""Apply/rollback the qualified runtime profile, preserving UI selections/data."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=['status','enable','disable'])
    p.add_argument('--restart',action='store_true',help='Restart only idle agps-bevfusion container')
    p.add_argument('--manifest',type=Path,default=ROOT/'data/bevfusion/artifacts/runtime-optimization-20261111-v6/admission.json',
                   help='Qualified manifest to enable; every source/evidence binding is checked')
    a=p.parse_args()
    from calibration_system.bevfusion.config import BevFusionConfig
    from calibration_system.bevfusion.optimized_backend import validate_runtime_optimization
    from calibration_system.bevfusion.runtime_profile import select_runtime_profile
    from calibration_system.perception.runtime.exchange import atomic_json
    path=ROOT/'deploy/bevfusion/configs/frontend.json'
    cfg=BevFusionConfig.from_file(path)
    selection=Path(cfg.runtime_dir)/'runtime-optimization-selection.json'
    if a.action=='status':
        print(json.dumps(dict(configured_manifest=select_runtime_profile(cfg).runtime_optimization_manifest,
            active_model_unchanged=True,requires_worker_reload_after_change=True)));return
    control=ROOT/'data/bevfusion/runtime/control.json'
    if json.loads(control.read_text()).get('enabled'):
        raise SystemExit('BEVFusion正在检测；请先通过原目标检测开关关闭，再切换运行配置。')
    if a.action=='enable':
        manifest=a.manifest.resolve()
        candidate=replace(cfg,runtime_optimization_manifest=str(manifest))
        for mode in ('L','CL')if cfg.cl_enabled else('L',):validate_runtime_optimization(candidate,mode)
        value=dict(version=1,enabled=True,manifest=str(manifest.relative_to(ROOT)))
    else:
        value=dict(version=1,enabled=False)
    if not selection.exists()or value!=json.loads(selection.read_text()):
        folder=ROOT/'data/bevfusion/runtime/optimization-config-history';folder.mkdir(exist_ok=True)
        if selection.exists():
            with(folder/f'{time.time_ns()}-selection.json').open('xb')as stream:stream.write(selection.read_bytes())
        atomic_json(selection,value)
    if a.restart:
        subprocess.run(['docker','restart','agps-bevfusion'],check=True)
    print(json.dumps(dict(action=a.action,restarted_only_bevfusion=a.restart,original_controls_changed=False,
        original_calibration_or_weights_changed=False)))


if __name__=='__main__':main()
