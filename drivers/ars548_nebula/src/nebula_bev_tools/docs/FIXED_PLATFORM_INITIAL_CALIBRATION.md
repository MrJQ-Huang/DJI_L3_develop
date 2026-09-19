# Fixed-Platform Initial Calibration
> **INITIAL ENGINEERING ESTIMATE ONLY.** This profile is valid only for the
> current fixed ground setup. It is not a measured vehicle calibration and
> must not be used as final quantitative ground truth.

## Frame Definition

All frames use REP-103: x forward, y left, z up, with angles in radians.

```text
ground_base
  -> radar_front       xyz=(0, 0, 0.545), rpy=(0, 0, 0)
    -> continental     xyz=(0, 0, 0),     rpy=(0, 0, 0)
```

`ground_base` is the ground point vertically below the provisional radar
origin. The power-supply top is 0.500 m above ground. The radar housing is
approximately 0.090 m high, and its origin is temporarily approximated as the
housing center:

```text
z = 0.500 + 0.090 / 2 = 0.545 m
```

The radar is assumed upright, level and forward-facing, so x, y and all RPY
values are initially zero. The identity `radar_front -> continental` keeps the
Nebula-native message frame explicit while recording the temporary assumption
that its measurement origin and axes coincide with the estimated mount frame.

## Start TF Only

```bash
cd /home/zgx/Desktop/nebula
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch nebula_bev_tools fixed_platform_initial_tf.launch.py
```

Verify:

```bash
ros2 run tf2_ros tf2_echo ground_base continental
ros2 topic echo /tf_static --once
```

The expected translation from `continental` into `ground_base` is
approximately `(0, 0, 0.545)` with an identity rotation.

## Start TF and Radar-BEV

Start the Nebula driver or replay the packet bag first, then run:

```bash
ros2 launch nebula_bev_tools fixed_platform_initial_bev.launch.py
```

This launch transforms both the single-frame and Object-assisted temporal BEV
outputs into `ground_base`. Set RViz Fixed Frame to `ground_base`.

## Replacement Gate

Before vehicle experiments, replace this profile with a measured
`base_link -> radar_front` and a verified sensor reference-point transform.
Measure x/y/z and roll/pitch/yaw after the final bracket is rigidly installed.
Any mount change invalidates the previous profile. Record the calibration ID
and static TF in every quantitative rosbag.
