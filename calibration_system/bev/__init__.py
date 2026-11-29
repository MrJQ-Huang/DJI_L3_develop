"""Independent BEV service. Importing this package never imports GPU libraries."""

from .config import BevConfig
from .protocol import CLASSES, validate_control, validate_prediction

__all__ = ["BevConfig", "CLASSES", "validate_control", "validate_prediction"]
