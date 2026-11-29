"""Local, versioned latest-frame IPC with no ML dependency at import time."""
from .exchange import LatestFrameExchange, atomic_json, validate_request, result_matches

__all__ = ["LatestFrameExchange", "atomic_json", "validate_request", "result_matches"]
