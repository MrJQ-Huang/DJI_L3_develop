#!/usr/bin/env python3
"""Prepare/validate a bounded reference task pack without GPU or service access."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from calibration_system.bev.adaptation_data import (new_output, prepare_pack, read_json,
                                                   supervised_export, validate_manifest, write_new_json)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo-root', type=Path, default=ROOT)
    commands = parser.add_subparsers(dest='command', required=True)
    prepare = commands.add_parser('prepare', help='new output directory only; defaults keep all review pending')
    prepare.add_argument('--output', type=Path, required=True)
    prepare.add_argument('--contact-sheet', action='store_true', help='optional cv2/numpy image derivative')
    prepare.add_argument('--reviewed-empty-by', help='explicit attestation AFTER viewing all twelve planned images')
    prepare.add_argument('--reviewed-at', help='timezone-aware ISO timestamp for the 2D review')
    prepare.add_argument('--review-note', help='describe actual image review and its limited scope')
    validate = commands.add_parser('validate', help='verify immutable provenance, hashes, roles and label states')
    validate.add_argument('manifest', type=Path)
    export = commands.add_parser('export-supervised', help='evaluation only; refuses requested unreviewed 3D')
    export.add_argument('manifest', type=Path)
    export.add_argument('--task-id', action='append', help='explicit reviewed subset; default all non-calibration tasks')
    export.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == 'prepare':
            output, report = prepare_pack(args.repo_root, args.output, reviewer=args.reviewed_empty_by,
                                          reviewed_at=args.reviewed_at, note=args.review_note,
                                          contact=args.contact_sheet)
            report['pack'] = str(output)
        else:
            manifest = read_json(args.manifest)
            if args.command == 'validate':
                report = validate_manifest(args.repo_root, manifest)
            else:
                result = supervised_export(args.repo_root, manifest, args.task_id)
                output = new_output(args.repo_root, args.output)
                output.parent.mkdir(parents=True, exist_ok=True)
                write_new_json(output, result)
                report = dict(output=str(output), exported=len(result['tasks']))
    except (ValueError, OSError) as exc:
        parser.exit(2, f'error: {exc}\n')
    print(json.dumps(report, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
