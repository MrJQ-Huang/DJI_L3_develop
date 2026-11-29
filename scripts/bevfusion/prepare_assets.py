#!/usr/bin/env python3
"""Download pinned upstream artifacts into BEVFusion-owned directories only."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import urllib.request

ROOT=Path(__file__).resolve().parents[2]
COMMIT='fe25f7a51d36e3702f961e198894580d83c4387b'
MODELS={
    'L':('bevfusion_lidar_voxel0075_second_secfpn_8xb4-cyclic-20e_nus-3d-2628f933.pth',
         '2628f933277774e194932815ea1a5d66a0bd9f69ebc8d9040e8c92760bb6652e'),
    'CL':('bevfusion_lidar-cam_voxel0075_second_secfpn_8xb4-cyclic-20e_nus-3d-5239b1af.pth',
          'e68c6c084d8971f4f879751b0ed3981f575c24ee3cf385a1e39197c26a9bb3ab')}


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb')as stream:
        for block in iter(lambda:stream.read(8*1024*1024),b''):digest.update(block)
    return digest.hexdigest()


def prepare():
    root=ROOT/'data/bevfusion';artifacts=root/'artifacts';artifacts.mkdir(parents=True,exist_ok=True)
    upstream=artifacts/'mmdetection3d';working=root/'workspaces/mmdetection3d'
    if not upstream.exists():
        subprocess.run(['git','clone','--depth','1','--branch','v1.4.0',
            'https://github.com/open-mmlab/mmdetection3d.git',str(upstream)],check=True)
    if subprocess.check_output(['git','-C',str(upstream),'rev-parse','HEAD'],text=True).strip()!=COMMIT:
        raise ValueError('upstream source commit mismatch')
    if not working.exists():
        working.parent.mkdir(parents=True,exist_ok=True);shutil.copytree(upstream,working,symlinks=True)
    if subprocess.check_output(['git','-C',str(working),'rev-parse','HEAD'],text=True).strip()!=COMMIT:
        raise ValueError('working source commit mismatch')
    build=working/'projects/BEVFusion/setup.py';original=(upstream/'projects/BEVFusion/setup.py').read_text()
    patched=original
    for arch in ['70','75','80','86']:
        patched=patched.replace(f"            '-gencode=arch=compute_{arch},code=sm_{arch}',\n",'')
    patched=patched.replace("'-D__CUDA_NO_HALF2_OPERATORS__',",
        "'-D__CUDA_NO_HALF2_OPERATORS__',\n            '-gencode=arch=compute_110,code=sm_110',")
    if build.read_text()not in (original,patched):raise ValueError('unrecognized build recipe modifications')
    build.write_text(patched)
    models={};folder=artifacts/'checkpoints';folder.mkdir(exist_ok=True)
    for mode,(name,digest)in MODELS.items():
        path=folder/name;url='https://download.openmmlab.com/mmdetection3d/v1.1.0_models/bevfusion/'+name
        if not path.exists():
            temporary=path.with_suffix('.part')
            with urllib.request.urlopen(url,timeout=60)as source,temporary.open('wb')as target:
                shutil.copyfileobj(source,target,1024*1024)
            if sha(temporary)!=digest:raise ValueError('downloaded official model hash mismatch')
            temporary.replace(path)
        if sha(path)!=digest:raise ValueError('existing official model hash mismatch')
        config='projects/BEVFusion/configs/'+name.rsplit('-',1)[0]+'.py'
        models[mode]=dict(config=config,config_sha256=sha(working/config),
            checkpoint=dict(path=str(path.relative_to(ROOT)),sha256=digest,url=url))
    return root,working,models


def seal(root,working,models):
    files={str(p.relative_to(working)):sha(p)
        for prefix in ['mmdet3d','projects/BEVFusion','configs/_base_']
        for p in (working/prefix).rglob('*')if p.is_file()and p.suffix in ('.py','.so')}
    for folder in ['ops/voxel','ops/bev_pool']:
        if not list((working/'projects/BEVFusion/bevfusion'/folder).glob('*.so')):
            raise ValueError('compile Thor CUDA operators before sealing artifacts')
    manifest=dict(schema='agps-official-bevfusion-model-v1',source_repository='https://github.com/open-mmlab/mmdetection3d',
        source_commit=COMMIT,models=models,runtime_files=files,live_supported_modes=['L'],
        cl_limitation='Six trained camera views do not match the current ten-camera rig; real fusion disabled until adapted')
    path=root/'artifacts/model-manifest.json'
    if path.exists()and json.loads(path.read_text())!=manifest:
        raise ValueError('existing sealed artifact differs; preserve it and prepare a new version')
    path.write_text(json.dumps(manifest,indent=2));print(path)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--seal',action='store_true');args=p.parse_args()
    root,working,models=prepare()
    if args.seal:seal(root,working,models)
