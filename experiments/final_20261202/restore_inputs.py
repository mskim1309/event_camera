#!/usr/bin/env python3
"""Verify frozen evidence and restore small replay inputs without overwriting."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tempfile

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1] / 'event_mocap_unified'
INPUTS = (
    'result/pose_6mark4_auto_frame.csv',
    'result/pose_6mark4_auto_correspondence.csv',
    'result/pose_6mark4_auto_raw.csv',
    'result/pose_6mark4_auto_temporal.csv',
    'thesis_results/adaptive_delay_20261118/frozen_candidates.json',
)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_snapshot() -> dict[str, Path]:
    manifest = json.loads((HERE / 'data/manifest.json').read_text())
    sources = {}
    for entry in manifest['files']:
        relative = Path(entry['snapshot_relative_path'])
        if relative.is_absolute() or '..' in relative.parts:
            raise ValueError(f'Unsafe manifest path: {relative}')
        source = HERE / relative
        if source.stat().st_size != entry['bytes'] or sha256(source) != entry['sha256']:
            raise ValueError(f'Snapshot checksum mismatch: {relative}')
        sources[entry['project_relative_path']] = source
    if len(sources) != manifest['files_count']:
        raise ValueError('Snapshot file count mismatch')
    return sources


def restore(destination: Path, sources: dict[str, Path]) -> int:
    pairs = [(sources[name], destination / name) for name in INPUTS]
    for source, target in pairs:
        if target.exists() and sha256(target) != sha256(source):
            raise FileExistsError(f'Existing different file left untouched: {target}')
    count = 0
    for source, target in pairs:
        if target.exists():
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(prefix='.restore-', dir=target.parent, delete=False) as stream:
            temporary = Path(stream.name)
        try:
            shutil.copyfile(source, temporary)
            if sha256(temporary) != sha256(source):
                raise ValueError(f'Copy checksum mismatch: {target}')
            temporary.replace(target)
            count += 1
        finally:
            temporary.unlink(missing_ok=True)
    return count


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--destination', type=Path, default=PROJECT)
    args = parser.parse_args()
    sources = verify_snapshot()
    print(f'Verified {len(sources)} frozen evidence files')
    if not args.check_only:
        destination = args.destination.resolve()
        count = restore(destination, sources)
        print(f'Restored {count} missing inputs; {len(INPUTS)-count} already identical: {destination}')


if __name__ == '__main__':
    main()
