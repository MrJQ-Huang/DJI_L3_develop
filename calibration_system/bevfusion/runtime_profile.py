"""Separate runtime selection; never rewrite an annotation-bound frontend file."""
from dataclasses import replace
import json
from pathlib import Path

from .config import ROOT


def select_runtime_profile(config):
    if config.runtime_optimization_manifest:
        return config
    path=Path(config.runtime_dir)/'runtime-optimization-selection.json'
    if not path.exists():
        return config
    if path.is_symlink()or path.stat().st_size>65536:
        raise ValueError('invalid runtime optimization selection file')
    value=json.loads(path.read_text())
    if value.get('version')!=1 or type(value.get('enabled'))is not bool:
        raise ValueError('invalid runtime optimization selection version')
    if not value['enabled']:
        return config
    relative=Path(value['manifest'])
    manifest=(ROOT/relative).resolve()
    if relative.is_absolute()or not manifest.is_relative_to(ROOT/'data/bevfusion/artifacts'):
        raise ValueError('runtime optimization manifest must remain in isolated artifacts')
    return replace(config,runtime_optimization_manifest=str(manifest))
