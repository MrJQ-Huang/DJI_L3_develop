"""Adapters from Nebula messages to driver-independent radar records."""

from .nebula_ars548_adapter import (
    nebula_detection_list,
    nebula_object_list,
)
from .legacy_ars548_adapter import (
    legacy_detection_list,
    legacy_object_list,
)

__all__ = [
    'legacy_detection_list',
    'legacy_object_list',
    'nebula_detection_list',
    'nebula_object_list',
]
