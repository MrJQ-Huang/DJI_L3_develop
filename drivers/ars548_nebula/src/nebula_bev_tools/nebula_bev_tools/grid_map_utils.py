"""Shared conversion helpers for grid_map_msgs/GridMap messages."""

from copy import deepcopy

from grid_map_msgs.msg import GridMap
import numpy as np
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


def decode_multi_array(array):
    """Decode grid_map's column-major Float32MultiArray to [x_index, y_index]."""
    dimensions = {dimension.label: int(dimension.size)
                  for dimension in array.layout.dim}
    rows = dimensions.get('row_index')
    columns = dimensions.get('column_index')
    if rows is None or columns is None:
        raise ValueError('GridMap layer lacks row_index/column_index dimensions.')
    values = np.asarray(array.data, dtype=np.float32)
    if values.size != rows * columns:
        raise ValueError(
            f'GridMap layer has {values.size} values, expected {rows * columns}.')
    return values.reshape((rows, columns), order='F')


def encode_multi_array(values):
    """Encode a [x_index, y_index] float matrix using grid_map conventions."""
    values = np.asarray(values, dtype=np.float32)
    if values.ndim != 2:
        raise ValueError('GridMap layers must be two-dimensional.')
    rows, columns = values.shape
    message = Float32MultiArray()
    outer = MultiArrayDimension()
    outer.label = 'column_index'
    outer.size = columns
    outer.stride = rows * columns
    inner = MultiArrayDimension()
    inner.label = 'row_index'
    inner.size = rows
    inner.stride = rows
    message.layout.dim = [outer, inner]
    message.layout.data_offset = 0
    message.data = values.flatten(order='F').tolist()
    return message


def decode_grid_map(message, required_layers=None):
    """Return a name-to-matrix dictionary from a GridMap message."""
    encoded = dict(zip(message.layers, message.data))
    names = tuple(required_layers) if required_layers is not None else tuple(message.layers)
    missing = [name for name in names if name not in encoded]
    if missing:
        raise ValueError(f'Missing GridMap layers: {", ".join(missing)}')
    return {name: decode_multi_array(encoded[name]) for name in names}


def encode_grid_map(source, layers, basic_layers=None):
    """Copy GridMap geometry/header and replace layers with supplied matrices."""
    message = GridMap()
    message.header = deepcopy(source.header)
    message.info = deepcopy(source.info)
    message.layers = list(layers)
    message.basic_layers = list(basic_layers or ['occupancy'])
    message.data = [encode_multi_array(values) for values in layers.values()]
    message.outer_start_index = 0
    message.inner_start_index = 0
    return message


def grid_map_geometry(message, shape):
    """Create JSON-serializable geometry metadata for exported tensors."""
    return {
        'frame_id': message.header.frame_id,
        'resolution_m': float(message.info.resolution),
        'length_x_m': float(message.info.length_x),
        'length_y_m': float(message.info.length_y),
        'center_x_m': float(message.info.pose.position.x),
        'center_y_m': float(message.info.pose.position.y),
        'shape_x_y': [int(shape[0]), int(shape[1])],
        'buffer_order': (
            'axis 0 and axis 1 follow grid_map row_index/column_index; indices '
            'increase from maximum map coordinate toward minimum coordinate'),
    }
