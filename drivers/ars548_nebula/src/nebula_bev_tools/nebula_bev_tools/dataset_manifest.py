#!/usr/bin/env python3
"""Build and validate a scene-level manifest from exported BEV datasets."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path


def parse_arguments():
    parser = argparse.ArgumentParser(
        description='Validate scene-level BEV exports and write a manifest.')
    parser.add_argument('export_root')
    parser.add_argument('-o', '--output', required=True)
    parser.add_argument(
        '--require-assigned',
        action='store_true',
        help='Fail if any scene split is still unassigned.',
    )
    return parser.parse_args()


def main():
    args = parse_arguments()
    export_root = Path(args.export_root).expanduser().resolve()
    metadata_paths = sorted(export_root.rglob('metadata.json'))
    if not metadata_paths:
        raise SystemExit(f'No metadata.json found below {export_root}')

    scenes = []
    split_by_scene = {}
    errors = []
    for path in metadata_paths:
        metadata = json.loads(path.read_text(encoding='utf-8'))
        scene_id = str(metadata.get('scene_id', ''))
        split = str(metadata.get('split', 'unassigned'))
        if not scene_id or scene_id == 'unspecified':
            errors.append(f'{path}: missing unique scene_id')
            continue
        previous_split = split_by_scene.get(scene_id)
        if previous_split is not None and previous_split != split:
            errors.append(
                f'{scene_id}: conflicting splits '
                f'{previous_split} and {split}')
        split_by_scene[scene_id] = split
        if args.require_assigned and split == 'unassigned':
            errors.append(f'{scene_id}: split is unassigned')
        scenes.append({
            'scene_id': scene_id,
            'split': split,
            'directory': str(path.parent),
            'frame_count': int(metadata.get('frame_count', 0)),
            'first_timestamp_ns': metadata.get('first_timestamp_ns'),
            'last_timestamp_ns': metadata.get('last_timestamp_ns'),
            'channel_order': metadata.get('channel_order', []),
            'geometry': metadata.get('geometry'),
        })

    result = {
        'schema_version': 1,
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'export_root': str(export_root),
        'policy': (
            'Each continuous scene_id has exactly one train/val/test split; '
            'adjacent frames are never randomly split.'),
        'valid': not errors,
        'scene_count': len(scenes),
        'split_counts': {
            split: sum(scene['split'] == split for scene in scenes)
            for split in ('train', 'val', 'test', 'unassigned')
        },
        'scenes': scenes,
        'errors': errors,
    }
    output_path = Path(args.output).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        json.dumps(result, indent=2, ensure_ascii=True) + '\n',
        encoding='utf-8',
    )
    print(f'Wrote dataset manifest: {output_path}')
    if errors:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
