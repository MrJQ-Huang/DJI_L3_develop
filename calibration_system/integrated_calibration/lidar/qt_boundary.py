"""Derived QT hole-boundary samples; recorded point coordinates stay untouched."""
import numpy as np


def refined_plane(chunks, roi, tolerance=.02):
    """Refine the confirmed plate only; never use camera/extrinsic estimates.

    Mixed edge returns admitted by the generous ROI thickness can create
    false gaps. Refit a common plane to the recording, then use a 20 mm slab
    for the fallback's derived boundaries. Recorded hits remain unchanged.
    """
    points = np.concatenate(chunks)
    xyz = np.column_stack([points[name] for name in "xyz"]).astype(float)
    if len(xyz) < 100 or "plane_normal" not in roi:
        raise ValueError("QT板面精修需要已确认的自动板面和至少100个原始点")
    original_normal = np.asarray(roi["plane_normal"], dtype=float)
    normal, offset = original_normal.copy(), float(roi["plane_offset"])
    minimum = max(100, int(.3 * len(xyz)))
    for _ in range(8):
        selected = xyz[abs(xyz @ normal + offset) < tolerance]
        if len(selected) < minimum:
            raise ValueError("QT板面精修支持不足，保留原提取失败状态")
        center = selected.mean(axis=0)
        _, values, vectors = np.linalg.svd(selected - center, full_matrices=False)
        if values[1] < values[0] * .1:
            raise ValueError("QT板面精修点集中在一条线上，不能可靠确定板面")
        normal = vectors[-1]
        if normal @ original_normal < 0:
            normal = -normal
        offset = float(-normal @ center)
    center = xyz.mean(axis=0)
    old_distance = center @ original_normal + roi["plane_offset"]
    if normal @ original_normal < .98 or abs(center @ normal + offset - old_distance) > .03:
        raise ValueError("QT精修平面偏离已确认板面，拒绝自动切换")
    return dict(roi, plane_normal=normal.tolist(), plane_offset=offset, plane_tolerance_m=tolerance)


def gap_boundaries(ordered, roi, radius=.12):
    """Interpolate half a beam pitch into within-frame scanline gaps.

    The first/last plate hits lie outside a hole. Fitting those hits as the
    hole boundary biases a coarse scanner's circles outwards. The boundary
    lies between the last plate hit and the first missing beam sample.
    """
    if len(ordered) < 3:
        return np.empty((0, 3), dtype=np.float32)
    xyz = np.column_stack([ordered[name] for name in "xyz"]).astype(float)
    if "plane_normal" in roi:
        normal = np.array(roi["plane_normal"], dtype=float, copy=True)
        length = np.linalg.norm(normal)
        normal /= length
        offset = roi["plane_offset"] / length
    else:
        _, _, vectors = np.linalg.svd(xyz - xyz.mean(axis=0), full_matrices=False)
        normal = vectors[-1]
        offset = -normal @ xyz.mean(axis=0)
    flat = xyz - (xyz @ normal + offset)[:, None] * normal
    splits = np.r_[0, np.flatnonzero(np.diff(ordered["ring"])) + 1, len(ordered)]
    result = []
    for low, high in zip(splits[:-1], splits[1:]):
        row = flat[low:high]
        if len(row) < 5:
            continue
        delta = np.diff(row, axis=0)
        distance = np.linalg.norm(delta, axis=1)
        local = distance[(distance > .005) & (distance < radius)]
        if len(local) < 3:
            continue
        pitch = float(np.median(local))
        gaps = np.flatnonzero((distance > max(.06, 1.5 * pitch)) & (distance < 2 * radius + 3 * pitch))
        for index in gaps:
            step = delta[index] / distance[index] * (pitch / 2)
            result.extend((row[index] + step, row[index + 1] - step))
    return np.asarray(result, dtype=np.float32).reshape(-1, 3)


def write_edges(path, chunks):
    points = np.concatenate(chunks) if chunks else np.empty((0, 3), dtype=np.float32)
    header = ("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n")
    with path.open("wb") as stream:
        stream.write(header.encode("ascii"))
        stream.write(np.asarray(points, dtype="<f4").tobytes())
    return len(points)
