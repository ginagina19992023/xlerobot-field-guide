#!/usr/bin/env python3
"""Open a dataset the way training would and say exactly what is wrong: missing parquet footer, frame count mismatch, missing metadata, arms that never moved.

Usage:
    python verify_dataset.py --repo-id <user>/<dataset>
    python verify_dataset.py --all --json

Adapt before use:
    - Reads the HF cache under ~/.cache/huggingface/lerobot; LEROBOT_PYTHON path.
"""
from __future__ import annotations
import argparse
import json
import os
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import quiet
LEROBOT_PYTHON = Path.home() / 'miniconda3' / 'envs' / 'lerobot' / 'bin' / 'python'
if sys.executable != str(LEROBOT_PYTHON) and LEROBOT_PYTHON.is_file():
    try:
        import pyarrow.parquet
    except ImportError:
        os.execv(str(LEROBOT_PYTHON), [str(LEROBOT_PYTHON), os.path.abspath(__file__), *sys.argv[1:]])
DATASET_ROOT = Path.home() / '.cache' / 'huggingface' / 'lerobot'
EXPECTED_DIM = 17

def check(root: Path) -> dict:
    problems: list[str] = []
    facts: dict = {'path': str(root)}
    if not root.is_dir():
        return {'ok': False, 'problems': [f'no such directory: {root}'], 'facts': facts}
    info_path = root / 'meta' / 'info.json'
    if not info_path.is_file():
        return {'ok': False, 'problems': ['meta/info.json is missing — this is not a dataset'], 'facts': facts}
    try:
        info = json.loads(info_path.read_text())
    except Exception as e:
        return {'ok': False, 'problems': [f'meta/info.json is unreadable: {e}'], 'facts': facts}
    facts['episodes_claimed'] = info.get('total_episodes', 0)
    facts['frames_claimed'] = info.get('total_frames', 0)
    facts['fps'] = info.get('fps')
    if not facts['episodes_claimed']:
        problems.append('info.json says 0 episodes — nothing was ever saved')
    ep_dir = root / 'meta' / 'episodes'
    ep_files = sorted(ep_dir.rglob('*.parquet')) if ep_dir.is_dir() else []
    facts['episode_index_files'] = len(ep_files)
    if not ep_files:
        problems.append('meta/episodes/ has no parquet — the recording never finished; LeRobot cannot load this')
    data_files = sorted((root / 'data').rglob('*.parquet')) if (root / 'data').is_dir() else []
    facts['data_files'] = len(data_files)
    if not data_files:
        problems.append('data/ has no parquet files')
    rows = 0
    for f in data_files:
        try:
            import pyarrow.parquet as pq
            rows += pq.ParquetFile(f).metadata.num_rows
        except Exception as e:
            short = str(e).split('\n')[0][:120]
            problems.append(f'{f.relative_to(root)} is CORRUPT ({short}) — written by a recording that was killed before it could close the file')
    facts['frames_actual'] = rows
    if rows and facts['frames_claimed'] and (rows != facts['frames_claimed']):
        problems.append(f"info.json claims {facts['frames_claimed']} frames but the data holds {rows}")
    vids = sorted(root.rglob('*.mp4'))
    facts['videos'] = len(vids)
    facts['video_zero_bytes'] = [str(v.relative_to(root)) for v in vids if v.stat().st_size == 0]
    if facts['video_zero_bytes']:
        problems.append(f"empty video files: {', '.join(facts['video_zero_bytes'])}")
    png_files = list((root / 'images').rglob('*.png')) if (root / 'images').is_dir() else []
    if png_files:
        streams = len({p.parent for p in png_files})
        problems.append(f'images/ still holds {len(png_files)} raw PNG frames ({streams} streams) — an episode was interrupted while its video was being encoded')
    feats = info.get('features') or {}
    for key in ('observation.state', 'action'):
        shape = (feats.get(key) or {}).get('shape')
        facts[key] = shape
        if shape and list(shape) != [EXPECTED_DIM]:
            problems.append(f'{key} is {shape}, expected [{EXPECTED_DIM}] for this robot')
    if not problems:
        try:
            from lerobot.datasets.lerobot_dataset import LeRobotDataset
            repo_id = str(root.relative_to(DATASET_ROOT))
            ds = LeRobotDataset(repo_id, root=root)
            sample = ds[0]
            facts['loaded'] = True
            facts['episodes'] = ds.num_episodes
            facts['frames'] = ds.num_frames
            facts['cameras'] = sorted((k for k in sample if k.startswith('observation.images')))
        except Exception as e:
            facts['loaded'] = False
            problems.append(f'LeRobotDataset could not load it: {str(e).splitlines()[-1][:160]}')
    if not problems:
        try:
            import pyarrow.parquet as pq
            spans, n_rows = ([], 0)
            for f in data_files:
                tbl = pq.read_table(f, columns=['action'])
                rows = tbl.column('action').to_pylist()
                if not rows:
                    continue
                n_rows += len(rows)
                width = len(rows[0])
                for i in range(width):
                    col = [r[i] for r in rows if r is not None and len(r) > i]
                    if col:
                        spans.append(max(col) - min(col))
            if spans:
                widest = max(spans)
                facts['widest_action_span'] = round(float(widest), 4)
                facts['moving_dims'] = sum((1 for s in spans if s > 1.0))
                if widest < 1.0:
                    problems.append(f'nothing moves: the widest action span across all {len(spans)} dimensions is {widest:.4f} over {n_rows} frames. This loaded and encoded correctly but records a stationary arm -- a recording made with no teleop input reaching the robot. Do not train on it.')
        except Exception as e:
            facts['motion_check'] = f'skipped: {e}'
    return {'ok': not problems, 'problems': problems, 'facts': facts}

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--repo-id', help='e.g. <hf-user>/<dataset-name>')
    ap.add_argument('--all', action='store_true', help='check every dataset under the cache')
    ap.add_argument('--json', action='store_true')
    args = ap.parse_args()
    roots = []
    if args.repo_id:
        roots = [DATASET_ROOT / args.repo_id]
    elif args.all:
        for user in sorted(DATASET_ROOT.iterdir()):
            if not user.is_dir() or user.name in ('hub', 'calibration'):
                continue
            roots += [d for d in sorted(user.iterdir()) if d.is_dir()]
    else:
        ap.error('give --repo-id or --all')
    out = []
    for r in roots:
        res = check(r)
        try:
            res['repo_id'] = str(r.relative_to(DATASET_ROOT))
        except ValueError:
            res['repo_id'] = r.name
        out.append(res)
    if args.json:
        print(json.dumps(out, indent=1, ensure_ascii=False))
        return 0 if all((r['ok'] for r in out)) else 1
    for res in out:
        mark = 'USABLE  ' if res['ok'] else 'UNUSABLE'
        f = res['facts']
        print(f"\n[{mark}] {res['repo_id']}")
        print(f"    claims {f.get('episodes_claimed', 0)} episodes / {f.get('frames_claimed', 0)} frames; found {f.get('frames_actual', 0)} rows, {f.get('videos', 0)} videos, {f.get('episode_index_files', 0)} index files")
        for p in res['problems']:
            print(f'    !! {p}')
    return 0 if all((r['ok'] for r in out)) else 1
if __name__ == '__main__':
    raise SystemExit(main())
