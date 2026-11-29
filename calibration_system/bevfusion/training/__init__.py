"""Native GPU training qualification; importing this package is CPU-only."""
from .contract import build_plan, load_config

__all__ = ['build_plan', 'load_config']
