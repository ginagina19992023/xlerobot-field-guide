#!/usr/bin/env python3
"""Before a session: check Python, packages, serial-port permissions, calibration files, XLeVR install and disk space. Touches no hardware.

Usage:
    python preflight.py

Adapt before use:
    - Looks for ~/XLeRobot/XLeVR and the HF calibration cache.
"""
from __future__ import annotations
import glob
import importlib.metadata as md
import os
import shutil
import subprocess
import sys
from pathlib import Path
GREEN, YELLOW, RED, DIM, RESET = ('\x1b[32m', '\x1b[33m', '\x1b[31m', '\x1b[2m', '\x1b[0m')
if not sys.stdout.isatty() or os.environ.get('NO_COLOR'):
    GREEN = YELLOW = RED = DIM = RESET = ''
failures: list[str] = []
warnings: list[str] = []

def ok(label: str, detail: str='') -> None:
    print(f'  {GREEN}[ OK ]{RESET} {label}' + (f' {DIM}{detail}{RESET}' if detail else ''))

def warn(label: str, fix: str) -> None:
    print(f'  {YELLOW}[WARN]{RESET} {label}\n         {DIM}→ {fix}{RESET}')
    warnings.append(label)

def fail(label: str, fix: str) -> None:
    print(f'  {RED}[FAIL]{RESET} {label}\n         {DIM}→ {fix}{RESET}')
    failures.append(label)

def section(title: str) -> None:
    print(f'\n{title}')

def version_of(pkg: str) -> str | None:
    try:
        return md.version(pkg)
    except md.PackageNotFoundError:
        return None
section('Python environment')
py = sys.version_info
if py >= (3, 12):
    ok('Python >= 3.12', f'{py.major}.{py.minor}.{py.micro}')
else:
    fail(f'Python {py.major}.{py.minor} is too old — LeRobot requires >= 3.12', 'conda create -y -n lerobot python=3.12 && conda activate lerobot')
env = os.environ.get('CONDA_DEFAULT_ENV')
if env == 'lerobot':
    ok('conda env', env)
elif env:
    warn(f"conda env is '{env}', expected 'lerobot'", 'conda activate lerobot')
else:
    warn('not inside a conda env', 'conda activate lerobot')
section('Packages')
lerobot_version = version_of('lerobot')
if lerobot_version:
    ok('lerobot', lerobot_version)
else:
    fail('lerobot not installed', 'cd ~/lerobot && pip install -e .[feetech,dataset]')
try:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    ok('LeRobotDataset imports', 'lerobot.datasets.lerobot_dataset')
except ImportError as e:
    if 'datasets' in str(e):
        fail("the 'dataset' extra is missing", 'cd ~/lerobot && pip install -e .[dataset]')
    else:
        fail(f'cannot import LeRobotDataset: {e}', 'check the install')
except Exception as e:
    fail(f'unexpected error importing LeRobotDataset: {e}', 'check the install')
if version_of('feetech-servo-sdk'):
    ok('feetech-servo-sdk', version_of('feetech-servo-sdk'))
else:
    fail('feetech-servo-sdk missing — no driver for the STS3215 servos', 'cd ~/lerobot && pip install -e .[feetech]')
try:
    import torch
    ok('torch', torch.__version__)
    if torch.cuda.is_available():
        ok('CUDA', torch.cuda.get_device_name(0))
    else:
        warn('CUDA unavailable — training will fall back to CPU', 'update the NVIDIA driver on the Windows host, never inside WSL')
except ImportError:
    fail('torch not installed', 'cd ~/lerobot && pip install -e .[feetech,dataset]')
section('Arms (serial)')
ports = sorted(glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*'))
if len(ports) >= 2:
    ok(f'{len(ports)} serial devices', ' '.join(ports))
elif len(ports) == 1:
    warn(f'only one serial device ({ports[0]}) — a bimanual setup needs two', 'attach the second arm')
else:
    fail('no serial devices', 'Windows: usbipd attach --wsl --busid <id> from an Administrator PowerShell, and note it must be redone after every reboot or wsl --shutdown')
if ports:
    groups: list[str] = []
    try:
        groups = subprocess.run(['id', '-nG'], capture_output=True, text=True, timeout=5).stdout.split()
    except Exception:
        pass
    if 'dialout' in groups:
        ok('user is in the dialout group')
    else:
        fail('not in the dialout group — every port open will fail with Permission denied', 'sudo usermod -aG dialout $USER, then wsl --shutdown and re-attach')
    unreadable = [p for p in ports if not os.access(p, os.R_OK | os.W_OK)]
    if unreadable:
        fail(f"no read/write access to {' '.join(unreadable)}", 'see the dialout fix above')
    else:
        ok('serial devices are readable and writable')
section('Calibration')
calib_root = Path.home() / '.cache' / 'huggingface' / 'lerobot' / 'calibration'
if calib_root.is_dir():
    files = sorted(calib_root.rglob('*.json'))
    if files:
        ok(f'{len(files)} calibration file(s)', ', '.join((f.stem for f in files)))
        print(f'         {DIM}back this up: {calib_root}{RESET}')
    else:
        warn(f'{calib_root} exists but is empty', 'run lerobot-calibrate for each arm')
else:
    warn('no calibration found', 'run lerobot-calibrate for each arm before teleoperating')
section('Hugging Face')
try:
    from huggingface_hub import whoami
    info = whoami()
    ok('logged in', info.get('name', '?'))
    orgs = [o['name'] for o in info.get('orgs', [])]
    if orgs:
        ok('organizations', ', '.join(orgs))
    else:
        warn('no organization — datasets would land under a personal account', 'create a team org on huggingface.co so datasets outlive any one laptop')
except ImportError:
    fail('huggingface_hub not installed', 'pip install huggingface_hub')
except Exception:
    fail('not logged in — an upload failing after 50 episodes is a bad afternoon', 'hf auth login')
section('XLeVR')
xlevr = Path.home() / 'XLeRobot' / 'XLeVR'
if xlevr.is_dir():
    ok('XLeVR present', str(xlevr))
    if (xlevr / 'vr_monitor.py').is_file():
        ok('vr_monitor.py found')
    else:
        warn('vr_monitor.py not found — layout may have changed upstream', f'ls {xlevr}')
else:
    warn('XLeRobot not cloned', 'cd ~ && git clone https://github.com/Vector-Wangel/XLeRobot.git')
section('Disk')
free_gb = shutil.disk_usage(Path.home()).free / 1000000000.0
if free_gb >= 20:
    ok('free space', f'{free_gb:.0f} GB')
elif free_gb >= 5:
    warn(f'only {free_gb:.0f} GB free — episode video adds up fast', 'clear caches or build artifacts')
else:
    fail(f'only {free_gb:.1f} GB free', 'recording will fail partway through')
print()
if failures:
    print(f'{RED}{len(failures)} blocking issue(s):{RESET}')
    for f_ in failures:
        print(f'  - {f_}')
if warnings:
    print(f'{YELLOW}{len(warnings)} warning(s):{RESET}')
    for w in warnings:
        print(f'  - {w}')
if not failures and (not warnings):
    print(f'{GREEN}Ready.{RESET}')
elif not failures:
    print(f'\n{GREEN}No blockers — safe to proceed.{RESET}')
sys.exit(1 if failures else 0)
