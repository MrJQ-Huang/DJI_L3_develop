"""Canonical semantics for the ARS548 single-frame Radar-BEV layers."""


CHANNEL_ORDER = (
    'occupancy',
    'velocity_x',
    'velocity_y',
    'rcs',
    'confidence',
    'detection_count',
)


CHANNEL_SCHEMA = {
    'occupancy': {
        'unit': '1 (normalized score)',
        'defined_range': [0.0, 1.0],
        'meaning': (
            'Detection count divided by detection_count_saturation, capped at 1; '
            'ObjectList footprints overwrite the value with 1.'),
        'zero_meaning': 'No accepted detection and no accepted object footprint.',
        'nan_meaning': (
            'Not used in the computational topic; used as masked background in '
            'the visualization topic.'),
    },
    'velocity_x': {
        'unit': 'm/s',
        'defined_range': None,
        'meaning': (
            'PPV-weighted Detection radial velocity projected onto radar x; '
            'ObjectList footprints use configured relative or absolute x velocity.'),
        'zero_meaning': (
            'Either background or a valid stationary/zero-x-velocity cell; inspect '
            'occupancy and detection_count to disambiguate.'),
        'nan_meaning': (
            'Not used in the computational topic; marks background in the '
            'visualization topic.'),
    },
    'velocity_y': {
        'unit': 'm/s',
        'defined_range': None,
        'meaning': (
            'PPV-weighted Detection radial velocity projected onto radar y; '
            'ObjectList footprints use configured relative or absolute y velocity.'),
        'zero_meaning': (
            'Either background or a valid stationary/zero-y-velocity cell; inspect '
            'occupancy and detection_count to disambiguate.'),
        'nan_meaning': (
            'Not used in the computational topic; marks background in the '
            'visualization topic.'),
    },
    'rcs': {
        'unit': 'dBsm (driver stores the ARS548 Detection RCS as int8)',
        'defined_range': [-128.0, 127.0],
        'meaning': 'Maximum or mean Detection RCS in the cell, selected by parameter.',
        'zero_meaning': 'A valid 0 dBsm measurement; zero does not mean missing.',
        'nan_meaning': 'No accepted Detection RCS in the cell.',
    },
    'confidence': {
        'unit': '1 (normalized probability)',
        'defined_range': [0.0, 1.0],
        'meaning': (
            'Maximum Detection PPV/100; ObjectList footprints may raise it with '
            'existence_probability/100.'),
        'zero_meaning': (
            'No positive confidence, or an accepted Detection whose PPV is zero.'),
        'nan_meaning': (
            'Not used in the computational topic; marks background in the '
            'visualization topic.'),
    },
    'detection_count': {
        'unit': 'detections/cell/frame',
        'defined_range': [0.0, 800.0],
        'meaning': 'Number of accepted DetectionList points projected into the cell.',
        'zero_meaning': (
            'No accepted Detection in the cell; Object-only footprints can still have '
            'occupancy=1 while detection_count=0.'),
        'nan_meaning': (
            'Not used in the computational topic; marks zero-count background in '
            'the visualization topic.'),
    },
}


PERSISTENCE_SCHEMA = {
    'unit': '1 (normalized temporal support)',
    'defined_range': [0.0, 1.0],
    'meaning': (
        'Maximum of decayed historical occupancy and current Object ID continuity; '
        'higher values indicate stronger temporal support.'),
    'zero_meaning': 'No current or retained temporal support.',
    'nan_meaning': 'Used only as masked background in visualization output.',
}


TEMPORAL_CHANNEL_ORDER = CHANNEL_ORDER + ('persistence',)
