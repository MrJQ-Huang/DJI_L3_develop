"""Plane proposals reused from the legacy ROI tool; no extrinsic estimation."""
from itertools import combinations, product

import numpy as np
from scipy import ndimage


def plane_candidates(xyz, number=7, *, vertical_only=False, max_points=None):
    p = np.asarray(xyz, dtype=float)
    p = p[np.isfinite(p).all(axis=1)]
    rng = np.random.default_rng(42)
    if max_points and len(p) > max_points:
        p = p[rng.choice(len(p), max_points, replace=False)]
    result = []
    for _ in range(number):
        if len(p) < 100:
            break
        sample = p[rng.choice(len(p), min(7000, len(p)), replace=False)]
        best, score = None, 0
        for _ in range(650):
            a, b, c = sample[rng.choice(len(sample), 3, False)]
            n = np.cross(b - a, c - a)
            length = np.linalg.norm(n)
            if length < 1e-8:
                continue
            n /= length
            if vertical_only and abs(n[2]) > .65:
                continue
            d = -n @ a
            count = np.count_nonzero(abs(sample @ n + d) < .018)
            if count > score:
                best, score = (n, d), count
        if best is None:
            break
        n, d = best
        if n[0] > 0:
            n, d = -n, -d
        mask = abs(p @ n + d) < .035
        q, p = p[mask], p[~mask]
        axis = [0, 0, 1] if abs(n[2]) < .95 else [1, 0, 0]
        u = np.cross(axis, n)
        u /= np.linalg.norm(u)
        result.append(dict(n=n, d=d, u=u, v=np.cross(n, u), xyz=q))
    return result


def roi_mask(xyz, roi):
    xyz = np.asarray(xyz)
    low = np.array([roi[f"{a}_min"] for a in "xyz"])
    high = np.array([roi[f"{a}_max"] for a in "xyz"])
    mask = np.isfinite(xyz).all(axis=1) & (xyz >= low).all(axis=1) & (xyz <= high).all(axis=1)
    if "plane_normal" in roi:
        mask &= abs(xyz @ np.asarray(roi["plane_normal"]) + roi["plane_offset"]) <= roi["plane_tolerance_m"]
    return mask


def _board_planes(xyz, board_size, *, spatial_search=False):
    """Search beyond dominant walls, then refit bounded planar components.

    RANSAC uses a bounded sample only to propose planes. Hole geometry must
    use the original point density, including points removed during peeling.
    """
    xyz = np.asarray(xyz, dtype=float)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    search = xyz
    if spatial_search:
        # QT's dense near-horizontal returns otherwise dominate random plane
        # proposals. Only the search sample changes; hole geometry uses xyz.
        _, indices = np.unique(np.floor(xyz / .04).astype(np.int64), axis=0, return_index=True)
        search = xyz[indices]
        for plane in plane_candidates(search, number=8, max_points=120000):
            if abs(plane["n"][2]) > .85:
                search = search[abs(search @ plane["n"] + plane["d"]) > .05]
    for seed in plane_candidates(search, number=32 if spatial_search else 24,
                                 max_points=120000, vertical_only=spatial_search):
        n, d, u, v = (seed[key] for key in ("n", "d", "u", "v"))
        distances = abs(xyz @ n + d)
        yield dict(seed, xyz=xyz[distances < .035])
        near = xyz[distances < .08]
        if len(near) < 100:
            continue
        uv = np.column_stack((near @ u, near @ v))
        cell = .03
        origin = uv.min(axis=0) - 3 * cell
        pixels = np.floor((uv - origin) / cell).astype(int)
        shape = pixels.max(axis=0) + 4
        if np.prod(shape) > 4_000_000:
            continue
        occupied = np.zeros(tuple(shape), dtype=bool)
        occupied[pixels[:, 0], pixels[:, 1]] = True
        labels, _ = ndimage.label(ndimage.binary_closing(occupied, iterations=2))
        membership = labels[pixels[:, 0], pixels[:, 1]]
        for label, region in enumerate(ndimage.find_objects(labels), 1):
            if region is None:
                continue
            extent = np.array([part.stop - part.start for part in region]) * cell
            if min(extent) < min(board_size) * .5 or max(extent) < max(board_size) * .6 or max(extent) > max(board_size) * 2:
                continue
            points = near[membership == label]
            if len(points) < 100:
                continue
            # Trim nearby frame/background points before using the local
            # normal. No camera-to-lidar transform or fixed forward crop.
            for _ in range(3):
                center = points.mean(axis=0)
                _, _, vectors = np.linalg.svd(points - center, full_matrices=False)
                normal = vectors[-1]
                offset = float(-normal @ center)
                keep = abs(points @ normal + offset) < .02
                if np.count_nonzero(keep) < 100:
                    break
                points = points[keep]
            if np.count_nonzero(keep) < 100:
                continue
            if normal[0] > 0:
                normal, offset = -normal, -offset
            axis = [0, 0, 1] if abs(normal[2]) < .95 else [1, 0, 0]
            local_u = np.cross(axis, normal)
            local_u /= np.linalg.norm(local_u)
            local_v = np.cross(normal, local_u)
            bounds = np.column_stack((points @ local_u, points @ local_v))
            full = xyz[abs(xyz @ normal + offset) < .035]
            projected = np.column_stack((full @ local_u, full @ local_v))
            inside = (projected >= bounds.min(axis=0) - .1).all(axis=1) & (projected <= bounds.max(axis=0) + .1).all(axis=1)
            yield dict(n=normal, d=offset, u=local_u, v=local_v, xyz=full[inside])


def board_candidates(xyz, *, board_size=(1.4, 1.), hole_spacing=(.5, .4), radius=.12, spatial_search=False, raster_cell=.02):
    expected = np.sort([*hole_spacing, *hole_spacing,
                        np.linalg.norm(hole_spacing), np.linalg.norm(hole_spacing)])
    result = []
    cell = raster_cell
    for plane in _board_planes(xyz, board_size, spatial_search=spatial_search):
        n, d, u, v, points = (plane[k] for k in ("n", "d", "u", "v", "xyz"))
        if len(points) < 100:
            continue
        uv = np.column_stack((points @ u, points @ v))
        origin = uv.min(axis=0) - 3 * cell
        pixels = np.floor((uv - origin) / cell).astype(int)
        shape = pixels.max(axis=0) + 4
        if np.prod(shape) > 4_000_000:
            continue
        occupied = np.zeros(tuple(shape), dtype=bool)
        occupied[pixels[:, 0], pixels[:, 1]] = True
        occupied = ndimage.binary_closing(occupied, iterations=2)
        holes, count = ndimage.label(ndimage.binary_fill_holes(occupied) & ~occupied)
        centers = []
        for label, region in enumerate(ndimage.find_objects(holes), 1):
            if region is None:
                continue
            local = np.column_stack(np.where(holes[region] == label))
            area = len(local) * cell * cell
            r = np.sqrt(area / np.pi)
            extent = np.ptp(local, axis=0) * cell
            if abs(r - radius) > .05 or min(extent) < .12 or max(extent) > .36:
                continue
            center = (local.mean(axis=0) + [s.start for s in region] + .5) * cell + origin
            centers.append((center, abs(r - radius)))
        centers = sorted(centers, key=lambda entry: entry[1])[:16]
        for group in combinations(centers, 4):
            holes_uv = np.array([entry[0] for entry in group])
            distances = np.sort([np.linalg.norm(a - b) for a, b in combinations(holes_uv, 2)])
            error = float(np.max(abs(distances - expected)))
            if error > .06:
                continue
            center = holes_uv.mean(axis=0)
            _, vectors = np.linalg.eigh((holes_uv - center).T @ (holes_uv - center))
            wide, short = vectors[:, 1], vectors[:, 0]
            delta = uv - center
            inside = (abs(delta @ wide) <= board_size[0] / 2 + .08) & (abs(delta @ short) <= board_size[1] / 2 + .08)
            if np.count_nonzero(inside) < 100:
                continue
            center3 = center[0] * u + center[1] * v - d * n
            if any(np.linalg.norm(center3 - np.array(old["center"])) < .15 for old in result):
                continue
            w3, h3 = wide[0] * u + wide[1] * v, short[0] * u + short[1] * v
            corners = np.array([center3 + a * w3 * (board_size[0] / 2 + .08)
                + b * h3 * (board_size[1] / 2 + .08) + c * n * .06
                for a, b, c in product((-1, 1), repeat=3)])
            roi = {f"{axis}_{bound}": float(corners[:, i].min() if bound == "min" else corners[:, i].max())
                   for i, axis in enumerate("xyz") for bound in ("min", "max")}
            roi.update(plane_normal=n.tolist(), plane_offset=float(d), plane_tolerance_m=.06)
            result.append(dict(roi=roi, center=center3.tolist(), geometry_error_m=error,
                points=int(np.count_nonzero(inside)),
                hole_centers=(holes_uv[:, :1] * u + holes_uv[:, 1:] * v - d * n).tolist()))
    return sorted(result, key=lambda item: (item["geometry_error_m"], -item["points"]))[:8]
