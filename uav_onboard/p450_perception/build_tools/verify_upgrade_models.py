"""Replay the existing person fixtures on the Jetson and compare CenterPoint heads."""

import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from centerpoint import CenterPointPerson
from models import PointPillarsPerson, YoloPerson
from pointcloud_prep import yaw_rotation


def lidar_samples(directory):
    for index in range(3):
        xyzi = np.fromfile(directory / f'{index:06}.bin', '<f4').reshape(-1, 4)
        xyzi[:, 2] += 1.73
        xyzt = np.c_[xyzi, np.zeros(len(xyzi), dtype=np.float32)]
        for angle in (0, 90, 180):
            points = xyzt.copy()
            points[:, :3] = points[:, :3] @ yaw_rotation(np.deg2rad(angle)).T
            yield f'{index:06}/{angle}', points


def compare_centers(first, second):
    delta = {}
    for key, first_boxes in first.items():
        second_boxes = second[key]
        distances = []
        if len(second_boxes):
            for box in first_boxes:
                distances.append(float(np.min(np.linalg.norm(second_boxes[:, :3] - box[:3], axis=1))))
        delta[key] = dict(reference_count=len(first_boxes), active_count=len(second_boxes),
                          worst_nearest_center_distance_m=max(distances, default=None))
    return delta


def median_time(call, repetitions):
    elapsed = []
    for _ in range(repetitions + 3):
        tick = time.monotonic()
        output = call()
        elapsed.append(time.monotonic() - tick)
    return output, round(1000 * float(np.median(elapsed[3:])), 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--fixtures', type=Path, default=ROOT / 'build_tools')
    parser.add_argument('--reference', type=Path, default=ROOT / 'models/centerpoint_rpn_reference.plan')
    args = parser.parse_args()
    samples = dict(lidar_samples(args.fixtures))
    captures, report = {}, {}
    for name, path in (('reference', args.reference), ('active', ROOT / 'models/centerpoint_rpn.plan')):
        model = CenterPointPerson(head_path=path)
        durations = []
        model.detect_ground(samples['000000/0'], .28)
        captures[name] = {}
        for label, points in samples.items():
            output, latency = median_time(lambda: model.detect_ground(points, .28), 3)
            captures[name][label] = output
            durations.append(latency)
        report[name] = {'median_inference_ms': round(float(np.median(durations)), 2),
                        'counts': {label: len(value) for label, value in captures[name].items()}}
        model.close()
    report['comparison'] = compare_centers(captures['reference'], captures['active'])

    model = PointPillarsPerson()
    report['pointpillars'] = {}
    for angle in (0, 180):
        points = samples[f'000000/{angle}'].copy()
        points[:, 3] = 255 * (points[:, 3] / .55) ** 2
        report['pointpillars'][str(angle)] = model.detect_ground(points, .28).tolist()
    model.close()

    cv2.setNumThreads(1)
    rgb = cv2.imread(str(args.fixtures / 'bus.jpg'))
    rgb = cv2.resize(rgb, (round(rgb.shape[1] * .40), round(rgb.shape[0] * .40)))
    canvas = np.zeros((480, 640, 3), dtype=np.uint8)
    canvas[:rgb.shape[0], :rgb.shape[1]] = rgb
    for name in ('yolo11s', 'yolo11n'):
        model = YoloPerson(name)
        boxes, latency = median_time(lambda: model.detect(canvas, .35), 15)
        report[name] = {'median_inference_ms': latency, 'person_boxes': boxes}
        model.close()
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
