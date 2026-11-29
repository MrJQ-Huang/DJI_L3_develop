"""Explicit, read-only device probing; configured addresses are never discovery."""
from copy import deepcopy
from ..lidar.devices import read_identity


def probe_lidars(profiles):
    result = {}
    for model, profile in deepcopy(profiles).items():
        try:
            identity = read_identity(model, profile)
            result[model] = dict(found=True, identity=identity,
                device_ip=identity['device_ip'], configured_ip=profile['device_ip'], serial=identity['serial'])
        except (OSError, ValueError, RuntimeError) as exc:
            result[model] = dict(found=False, device_ip=None, configured_ip=profile['device_ip'],
                                 serial=profile.get('serial'), error=str(exc))
    return result
