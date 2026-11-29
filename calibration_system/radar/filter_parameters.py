"""Editable corner-detector parameters, independent of Qt and ROS."""
import math


# name: (label, default, minimum, maximum)
FILTER_PARAMETERS = {
    "range_min_m": ("最小距离 (m)", 0.2, 0.0, 1000.0),
    "range_max_m": ("最大距离 (m)", 80.0, 0.0, 1000.0),
    "azimuth_min_deg": ("最小方位角 (°)", -60.0, -180.0, 180.0),
    "azimuth_max_deg": ("最大方位角 (°)", 60.0, -180.0, 180.0),
    "elevation_min_deg": ("最小俯仰角 (°)", -12.0, -90.0, 90.0),
    "elevation_max_deg": ("最大俯仰角 (°)", 12.0, -90.0, 90.0),
    "min_rcs_dbsm": ("最低 RCS (dBsm)", 0.0, -128.0, 127.0),
    "min_ppv_percent": ("最低 PPV (%)", 50.0, 0.0, 100.0),
    "expected_range_m": ("优先距离 (m)", 0.0, 0.0, 1000.0),
    "expected_range_tolerance_m": ("优先距离容差 (m)", 1.0, 0.0, 1000.0),
}
DETECTION_MODES = {"indoor": "室内", "outdoor": "室外"}
FILTER_PARAMETER_NAMES = (*FILTER_PARAMETERS, "detection_mode")


def default_filter_parameters():
    return {**{name: spec[1] for name, spec in FILTER_PARAMETERS.items()},
            "detection_mode": "indoor"}


def validate_filter_parameters(values):
    if (not isinstance(values, dict) or
            set(values) not in (set(FILTER_PARAMETERS), set(FILTER_PARAMETER_NAMES))):
        raise ValueError("角反参数不完整或包含未知参数")
    result = {}
    for name, (label, _default, low, high) in FILTER_PARAMETERS.items():
        value = values[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{label} 必须是数值")
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{label} 必须在 {low:g} 至 {high:g} 之间")
        result[name] = float(value)
    for prefix, label in (("range", "距离"), ("azimuth", "方位角"),
                          ("elevation", "俯仰角")):
        suffix = "m" if prefix == "range" else "deg"
        if result[f"{prefix}_max_{suffix}"] <= result[f"{prefix}_min_{suffix}"]:
            raise ValueError(f"{label}上限必须大于下限")
    mode = values.get("detection_mode", "indoor")
    if not isinstance(mode, str) or mode not in DETECTION_MODES:
        raise ValueError("检测环境无效；请重启雷达以加载室内/室外检测功能")
    result["detection_mode"] = mode
    return result
