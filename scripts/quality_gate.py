#!/usr/bin/env python3
"""Check the last N episodes while you are still recording, report problems and pause on severe ones. Never edits data.

Usage:
    python quality_gate.py
    python quality_gate.py --root <dataset dir> --window 10

Adapt before use:
    - Defaults to the newest dataset in the HF cache and our log naming.
"""
from __future__ import annotations
import argparse
import collections
import json
import math
import os
import re
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
CLAMP_GOOD = 0.05
CLAMP_FAIL = 0.1
SHORT_EPISODE_RATIO = 0.4
STATE_PATH = Path('/tmp/robot_quality_gate.json')
DECISION_PATH = Path('/tmp/robot_quality_gate_decision')
GOOD, WARN, FAIL = ('GOOD', 'WARNING', 'FAIL')
CLAMP_RE = re.compile('\\[(left|right)\\] workspace clamp(?: -- ([A-Z ]+))?: \\(([-+0-9.]+),([-+0-9.]+)\\) -> \\(([-+0-9.]+),([-+0-9.]+)\\)(?:.*?\\[(\\d+)% of frames clamped)?')
COUNTER_RE = re.compile('\\[(left|right)\\] workspace clamp.*?% of frames clamped so far \\((\\d+)/(\\d+)\\)')
EPISODE_RE = re.compile('Recording episode (\\d+)')

def dataset_integrity(root: Path, tolerate_unencoded: int=0) -> dict:
    out = {'name': 'dataset_integrity', 'status': GOOD, 'problems': [], 'detail': {}}
    try:
        import pandas as pd
    except Exception as e:
        out['status'] = FAIL
        out['problems'].append(f'pandas not available: {e}')
        return out
    info_p = root / 'meta' / 'info.json'
    if not info_p.exists():
        out['status'] = FAIL
        out['problems'].append(f'not found: {info_p}')
        return out
    info = json.loads(info_p.read_text())
    d = out['detail']
    d['total_episodes'] = info.get('total_episodes')
    d['total_frames'] = info.get('total_frames')
    d['fps'] = info.get('fps')
    d['codebase_version'] = info.get('codebase_version')
    cams = [k for k, v in (info.get('features') or {}).items() if v.get('dtype') in ('video', 'image')]
    d['cameras'] = cams
    if len(cams) < 3:
        out['status'] = FAIL
        out['problems'].append(f'only {len(cams)} camera features, expected 3: {cams}')
    eps_files = sorted((root / 'meta' / 'episodes').glob('**/*.parquet'))
    if not eps_files:
        out['status'] = FAIL
        out['problems'].append('no parquet under meta/episodes')
        return out
    try:
        eps = pd.concat([pd.read_parquet(f) for f in eps_files], ignore_index=True)
    except Exception as e:
        out['status'] = FAIL
        out['problems'].append(f'meta/episodes unreadable: {e}')
        return out
    d['episodes_in_meta'] = int(len(eps))
    if d['total_episodes'] is not None and len(eps) != d['total_episodes']:
        out['status'] = FAIL
        out['problems'].append(f"info.json says {d['total_episodes']} episodes, episode metadata has only {len(eps)}")
    data_files = sorted((root / 'data').glob('**/*.parquet'))
    if not data_files:
        out['status'] = FAIL
        out['problems'].append('no parquet under data/')
        return out
    try:
        rows = 0
        for f in data_files:
            rows += len(pd.read_parquet(f, columns=['episode_index']))
    except Exception as e:
        out['status'] = FAIL
        out['problems'].append(f'data parquet unreadable: {e}')
        return out
    d['actual_frames'] = rows
    declared = int(eps['length'].sum()) if 'length' in eps else None
    d['declared_frames'] = declared
    if declared is not None and rows != declared:
        out['status'] = FAIL
        out['problems'].append(f'{declared} frames declared, {rows} rows in parquet')
    if d['total_frames'] is not None and rows != d['total_frames']:
        out['status'] = FAIL
        out['problems'].append(f"info.json says {d['total_frames']} frames, found {rows} rows")
    missing = []
    n_eps = len(eps)
    for cam in cams:
        col = f'videos/{cam}/chunk_index'
        if col not in eps.columns:
            missing.append(f'{cam}: no video index column in episode metadata')
            continue
        check = eps.iloc[:max(0, n_eps - tolerate_unencoded)]
        for _, r in check.iterrows():
            ci, fi = (r[col], r[f'videos/{cam}/file_index'])
            if ci is None or (isinstance(ci, float) and math.isnan(ci)):
                missing.append(f"{cam}: episode {int(r['episode_index'])} has no video index")
                break
            vp = root / 'videos' / cam / f'chunk-{int(ci):03d}' / f'file-{int(fi):03d}.mp4'
            if not vp.exists():
                missing.append(f'{cam}: missing file {vp.relative_to(root)}')
                break
    d['video_problems'] = missing
    if missing:
        out['status'] = FAIL
        out['problems'].extend(missing)
    return out

def episode_quality(root: Path, window: int=10) -> dict:
    out = {'name': 'episode_quality', 'status': GOOD, 'problems': [], 'detail': {}}
    try:
        import pandas as pd
    except Exception as e:
        out['status'] = WARN
        out['problems'].append(str(e))
        return out
    eps_files = sorted((root / 'meta' / 'episodes').glob('**/*.parquet'))
    if not eps_files:
        out['status'] = WARN
        out['problems'].append('no episode metadata')
        return out
    eps = pd.concat([pd.read_parquet(f, columns=['episode_index', 'length']) for f in eps_files], ignore_index=True).sort_values('episode_index')
    fps = json.loads((root / 'meta' / 'info.json').read_text()).get('fps') or 30
    recent = eps.tail(window)
    secs = (recent['length'] / fps).tolist()
    if not secs:
        out['status'] = WARN
        out['problems'].append('no episodes in the window')
        return out
    d = out['detail']
    d['window'] = int(len(secs))
    d['fps'] = fps
    d['mean_s'] = round(sum(secs) / len(secs), 1)
    d['min_s'] = round(min(secs), 1)
    d['max_s'] = round(max(secs), 1)
    med = sorted(secs)[len(secs) // 2]
    d['median_s'] = round(med, 1)
    shorts = [(int(e), round(s, 1)) for e, s in zip(recent['episode_index'], secs) if s < med * SHORT_EPISODE_RATIO]
    d['short_episodes'] = shorts
    if shorts:
        out['status'] = WARN
        out['problems'].append(f'very short episodes {shorts} (under {SHORT_EPISODE_RATIO:.0%} of the {med:.1f}s median) - probably saved by accident; check whether to re-record')
    return out

def _own_stdout_path() -> Path | None:
    try:
        p = Path(os.readlink('/proc/self/fd/1'))
        return p if p.is_file() or p.exists() else None
    except OSError:
        return None

def find_log() -> Path | None:
    env = os.environ.get('XLEROBOT_JOB_LOG')
    if env and Path(env).exists():
        return Path(env)
    own = _own_stdout_path()
    if own and own.name.startswith('robot_job_'):
        return own
    import glob
    logs = sorted(glob.glob('/tmp/robot_job_record-*.log'), key=os.path.getmtime)
    return Path(logs[-1]) if logs else None

def clamp_quality(log_path, window_frames=None, window_episodes: int=10) -> dict:
    out = {'name': 'clamp_quality', 'status': GOOD, 'problems': [], 'detail': {}}
    d = out['detail']
    if log_path is None or not Path(log_path).exists():
        out['status'] = WARN
        out['problems'].append('no recording log found, cannot count clamps (the recorded data is unaffected)')
        return out
    d['log'] = str(log_path)
    segments = []
    cur_ep = -1
    cur: list[str] = []
    with open(log_path, errors='replace') as fh:
        for line in fh:
            m = EPISODE_RE.search(line)
            if m:
                if cur_ep >= 0:
                    segments.append((cur_ep, cur))
                cur_ep, cur = (int(m.group(1)), [])
                continue
            cur.append(line)
    if cur_ep >= 0:
        segments.append((cur_ep, cur))
    d['episodes_in_log'] = len(segments)
    if not segments:
        out['status'] = WARN
        out['problems'].append("no 'Recording episode N' markers in the log, cannot count per episode")
        return out
    cut = max(0, len(segments) - window_episodes)
    before, recent = (segments[:cut], segments[cut:])
    d['window_episodes'] = [e for e, _ in recent]

    def last_counters(segs):
        acc = {}
        for _, lines in segs:
            for line in lines:
                m = COUNTER_RE.search(line)
                if m:
                    acc[m.group(1)] = (int(m.group(2)), int(m.group(3)))
        return acc
    base = last_counters(before)
    end = last_counters(recent)
    arms = collections.Counter()
    kinds = collections.Counter()
    radii = []
    settled = {}
    for _, lines in recent:
        for line in lines:
            m = CLAMP_RE.search(line)
            if not m:
                continue
            arm, tag = (m.group(1), m.group(2))
            y0, z0, y1, z1 = map(float, m.groups()[2:6])
            arms[arm] += 1
            r0 = math.hypot(y0, z0)
            radii.append(r0)
            if tag:
                kind = tag.strip().title()
            elif abs(y1 - 0.05) < 1e-06 and abs(z1 - z0) < 1e-09:
                kind = 'Forward floor'
            elif r0 - math.hypot(y1, z1) > 0.0001:
                kind = 'Reach arc'
            else:
                kind = 'Other'
            kinds[kind] += 1
            if m.group(7):
                settled[arm] = int(m.group(7))
    d['events'] = {'left': arms['left'], 'right': arms['right'], 'total': sum(arms.values())}
    d['events_note'] = 'event counts are throttled to one per 2 s; qualitative only, the rate is not computed from them'
    d['kinds'] = dict(kinds.most_common())
    d['reach_arc'] = kinds.get('Reach arc', 0)
    d['forward_floor'] = kinds.get('Forward floor', 0)
    d['at_the_table_floor'] = kinds.get('At The Table Floor', 0)
    d['settled_cumulative_pct'] = settled or None
    if radii:
        d['radius_min'] = round(min(radii), 3)
        d['radius_max'] = round(max(radii), 3)
        d['beyond_arc'] = sum((1 for r in radii if r > 0.235))
    if window_frames:
        d['window_frames_dataset'] = window_frames
    per_arm = {}
    for arm in ('left', 'right'):
        if arm not in end:
            continue
        c1, t1 = end[arm]
        c0, t0 = base.get(arm, (0, 0))
        dt = t1 - t0
        if dt <= 0:
            continue
        per_arm[arm] = {'clamped': c1 - c0, 'frames': dt, 'rate': round((c1 - c0) / dt, 4)}
    d['per_arm_window'] = per_arm
    if not per_arm:
        if end or base:
            out['status'] = WARN
            out['problems'].append('the log has clamp lines but no counters (older controller); only event counts available')
        else:
            d['clamp_rate'] = 0.0
            d['clamp_rate_pct'] = 0.0
            out['problems'].append('no clamp events in this batch - nothing is pushing against a limit')
        return out
    worst_arm = max(per_arm, key=lambda a: per_arm[a]['rate'])
    rate = per_arm[worst_arm]['rate']
    d['worst_arm'] = worst_arm
    d['clamp_rate'] = rate
    d['clamp_rate_pct'] = round(100 * rate, 1)
    if rate > CLAMP_FAIL:
        out['status'] = FAIL
        out['problems'].append(f'clamp rate {100 * rate:.1f}% ({worst_arm} arm) > {CLAMP_FAIL:.0%} - this batch teaches the policy to push into the limits. Fix the object position or workspace before recording more')
    elif rate > CLAMP_GOOD:
        out['status'] = WARN
        out['problems'].append(f'clamp rate {100 * rate:.1f}% ({worst_arm} arm), between {CLAMP_GOOD:.0%} and {CLAMP_FAIL:.0%} - usable, aim for <=5% next batch')
    return out

def run(root: Path, log_path: Path | None=None, window: int=10, tolerate_unencoded: int=0) -> dict:
    root = Path(root)
    integ = dataset_integrity(root, tolerate_unencoded=tolerate_unencoded)
    epq = episode_quality(root, window=window)
    wf = None
    try:
        import pandas as pd
        eps_files = sorted((root / 'meta' / 'episodes').glob('**/*.parquet'))
        eps = pd.concat([pd.read_parquet(f, columns=['episode_index', 'length']) for f in eps_files], ignore_index=True).sort_values('episode_index')
        wf = int(eps.tail(window)['length'].sum())
    except Exception:
        pass
    clamp = clamp_quality(log_path if log_path is not None else find_log(), window_frames=wf, window_episodes=window)
    checks = [integ, clamp, epq]
    order = {GOOD: 0, WARN: 1, FAIL: 2}
    verdict = max((c['status'] for c in checks), key=lambda s: order[s])
    return {'verdict': verdict, 'root': str(root), 'window': window, 'episodes_total': integ['detail'].get('total_episodes'), 'checks': checks, 'problems': [p for c in checks for p in c['problems']]}

def format_report(rep: dict) -> str:
    L = []
    v = rep['verdict']
    mark = {GOOD: '✅ GOOD', WARN: '⚠️  WARNING', FAIL: '❌ FAIL'}[v]
    L.append('')
    L.append('═' * 68)
    L.append(f"  quality gate  {mark}    {rep.get('episodes_total')} episodes recorded (checked the last {rep['window']})")
    L.append('═' * 68)
    for c in rep['checks']:
        d = c['detail']
        L.append(f"\n[{c['status']:<7}] {c['name']}")
        if c['name'] == 'dataset_integrity':
            L.append(f"   episodes {d.get('total_episodes')}   declared {d.get('declared_frames')} frames / found {d.get('actual_frames')} rows   fps {d.get('fps')}")
            L.append(f"   cameras {len(d.get('cameras') or [])}: " + ', '.join((x.split('.')[-1] for x in d.get('cameras') or [])))
        elif c['name'] == 'clamp_quality':
            if d.get('clamp_rate_pct') is not None:
                L.append(f"   clamp rate {d['clamp_rate_pct']}%   (GOOD <={CLAMP_GOOD:.0%} / WARN <={CLAMP_FAIL:.0%} / FAIL >{CLAMP_FAIL:.0%})")
            e = d.get('events') or {}
            L.append(f"   clamp events {e.get('total', 0)}  left {e.get('left', 0)}  right {e.get('right', 0)}")
            L.append(f"   Reach arc {d.get('reach_arc', 0)}   Forward floor {d.get('forward_floor', 0)}   At The Table Floor {d.get('at_the_table_floor', 0)}")
            sc = d.get('settled_cumulative_pct')
            if sc:
                txt = '  '.join((f'{k} {v}%' for k, v in sc.items()))
                L.append(f'   (controller running total {txt} - whole session, not this batch)')
            pa = d.get('per_arm_window') or {}
            for arm, v in pa.items():
                L.append(f"   batch {arm}: {v['clamped']}/{v['frames']} frames = {100 * v['rate']:.1f}%")
        elif c['name'] == 'episode_quality':
            L.append(f"   last {d.get('window')} episode lengths: mean {d.get('mean_s')}s   min {d.get('min_s')}s   max {d.get('max_s')}s   median {d.get('median_s')}s")
        for p in c['problems']:
            L.append(f'   • {p}')
    L.append('')
    return '\n'.join(L)

def publish(rep: dict, path: Path=STATE_PATH) -> None:
    try:
        hud = {GOOD: 'DATA OK — CONTINUE', WARN: 'DATA WARNING — CHECK SCREEN', FAIL: 'DATA WARNING — CHECK SCREEN'}[rep['verdict']]
        payload = dict(rep)
        payload['hud'] = hud
        payload['ts'] = __import__('time').time()
        tmp = path.with_suffix('.tmp')
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=1))
        tmp.replace(path)
    except Exception:
        pass
SESSION_PATH = Path('/tmp/robot_recording_session.json')

def publish_session(task_info: dict, recorded: int, total: int, every: int, last_verdict: str | None=None, path: Path=SESSION_PATH) -> None:
    try:
        nxt = None
        if every and every > 0:
            nxt = (every - recorded % every) % every
            if nxt == 0 and recorded > 0:
                nxt = 0
        payload = {'task': task_info or {}, 'episode': recorded, 'target': total, 'check_every': every, 'episodes_to_next_check': nxt, 'quality_status': last_verdict or '—', 'ts': __import__('time').time()}
        tmp = path.with_suffix('.tmp')
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=1))
        tmp.replace(path)
    except Exception:
        pass

def publish_checking(episode: int, total: int, path: Path=STATE_PATH) -> None:
    try:
        tmp = path.with_suffix('.tmp')
        tmp.write_text(json.dumps({'verdict': 'CHECKING', 'hud': f'{episode} / {total} — CHECKING DATA', 'ts': __import__('time').time()}, ensure_ascii=False))
        tmp.replace(path)
    except Exception:
        pass

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--root', help='dataset folder (default: newest in the HF cache)')
    ap.add_argument('--log', help='recording log (default: found automatically)')
    ap.add_argument('--window', type=int, default=10, help='how many recent episodes to check (default 10)')
    ap.add_argument('--json', action='store_true')
    a = ap.parse_args()
    if a.root:
        root = Path(a.root)
    else:
        cands = sorted((Path.home() / '.cache/huggingface/lerobot').glob('*/*'), key=lambda p: p.stat().st_mtime)
        cands = [c for c in cands if (c / 'meta/info.json').exists()]
        if not cands:
            print('no dataset found; pass --root', file=sys.stderr)
            return 2
        root = cands[-1]
    rep = run(root, Path(a.log) if a.log else None, window=a.window)
    if a.json:
        print(json.dumps(rep, ensure_ascii=False, indent=1))
    else:
        print(format_report(rep))
    return {GOOD: 0, WARN: 0, FAIL: 1}[rep['verdict']]
if __name__ == '__main__':
    raise SystemExit(main())
