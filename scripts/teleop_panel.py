#!/usr/bin/env python3
"""Workspace and head panel on port 8780: shows which limit (table floor, reach, box) is clamping the arm right now, and edits limits.

Usage:
    python teleop_panel.py      # standalone, config only
    # started automatically by vr_teleop.py --panel-port 8780
"""
from __future__ import annotations
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse
import teleop_config
DEFAULT_PORT = 8780

class PanelState:

    def __init__(self, session=None, cfg=None):
        self.session = session
        self.cfg = cfg or teleop_config.load()
        self.lock = threading.Lock()
        self.last_error: str | None = None

    def snapshot(self) -> dict:
        live = None
        if self.session is not None:
            try:
                live = self.session.telemetry()
            except Exception as exc:
                live = None
                self.last_error = f'telemetry failed: {exc}'
        cfg = self.cfg
        return {'live': live is not None, 'session': live, 'config': {'path': str(cfg.path), 'loaded_from_file': cfg.loaded_from_file, 'warnings': cfg.warnings, 'arms': {s: {'x': list(a.x), 'y': list(a.y), 'z': list(a.z), 'max_reach_m': a.max_reach_m} for s, a in cfg.arms.items()}, 'home_pose': list(cfg.home_pose), 'motion': {'max_step_m': cfg.motion.max_step_m, 'smoothing': cfg.motion.smoothing, 'scale': cfg.motion.scale, 'max_wrist_step_deg': cfg.motion.max_wrist_step_deg}, 'head': {'default_mode': cfg.head.default_mode, 'vr_follow': {'gain_pan': cfg.head.vr_follow.gain_pan, 'gain_tilt': cfg.head.vr_follow.gain_tilt, 'deadzone_deg': cfg.head.vr_follow.deadzone_deg, 'smoothing': cfg.head.vr_follow.smoothing, 'max_counts_per_tick': cfg.head.vr_follow.max_counts_per_tick}}, 'full_extension_m': teleop_config.ARM_FULL_EXTENSION_M}, 'last_error': self.last_error}

    def set_head_mode(self, mode: str) -> dict:
        ctl = getattr(self.session, 'head_ctl', None) if self.session else None
        if ctl is None:
            return {'ok': False, 'error': 'no head controller (teleop not running, or --no-extras)'}
        result = ctl.set_mode(mode)
        return {'ok': result == mode, 'mode': result, 'status': ctl.status}

    def head_action(self, action: str) -> dict:
        ctl = getattr(self.session, 'head_ctl', None) if self.session else None
        if ctl is None:
            return {'ok': False, 'error': 'no head controller'}
        if action == 'set_neutral':
            ok = ctl.set_vr_neutral()
            return {'ok': ok, 'status': ctl.status}
        if action == 'lock':
            ctl.set_mode('WORKSPACE_LOCK')
            return {'ok': True, 'status': ctl.status}
        if action == 'release':
            drv = getattr(ctl, 'driver', None)
            if drv is None:
                return {'ok': False, 'error': 'no head driver'}
            drv.release()
            return {'ok': True, 'status': 'head torque released'}
        if action == 'recenter':
            ok = ctl.set_vr_neutral()
            return {'ok': ok, 'status': ctl.status}
        return {'ok': False, 'error': f'unknown action {action!r}'}

    def set_config(self, key: str, value, force: bool=False) -> dict:
        session_live = self.session is not None and getattr(self.session, 'running', False)
        if session_live and (not teleop_config.is_runtime_safe(key)) and (not force):
            return {'ok': False, 'code': 409, 'error': f'{key} is a critical parameter — stop teleop before changing it'}
        raw = dict(self.cfg.raw) if self.cfg.raw else {}
        if not raw:
            raw = json.loads(json.dumps(teleop_config.DEFAULTS))
        updated = teleop_config.apply_update(raw, key, value)
        tmp = self.cfg.path.parent / '.teleop_safety.check.yaml'
        try:
            teleop_config.save(updated, tmp)
            probe = teleop_config.load(tmp)
        finally:
            tmp.unlink(missing_ok=True)
        rejected = [w for w in probe.warnings if key.split('.')[-1] in w]
        if rejected:
            return {'ok': False, 'code': 400, 'error': '; '.join(rejected)}
        teleop_config.save(updated, self.cfg.path)
        with self.lock:
            self.cfg = teleop_config.load(self.cfg.path)
            new = self.cfg
        applied_live = self._apply_live(new, key)
        return {'ok': True, 'applied_live': applied_live, 'note': None if applied_live else 'saved to file; takes effect on next start'}

    def _apply_live(self, cfg, key: str) -> bool:
        if self.session is None or not teleop_config.is_runtime_safe(key):
            return False
        changed = False
        parts = key.split('.')
        if parts[0] == 'arms':
            for side, filt in getattr(self.session, 'filters', {}).items():
                a = cfg.arm(side)
                lim = filt.limits
                if parts[2] == 'x':
                    lim.x = a.x
                elif parts[2] == 'y':
                    lim.y = a.y
                elif parts[2] == 'z':
                    lim.z = a.z
                elif parts[2] == 'max_reach_m':
                    lim.max_reach_m = a.max_reach_m
                changed = True
        elif key == 'motion.smoothing':
            for filt in getattr(self.session, 'filters', {}).values():
                filt.limits.smoothing = cfg.motion.smoothing
                changed = True
        elif key == 'motion.scale':
            self.session.scale = cfg.motion.scale
            getattr(self.session, 'anchors', {}).clear()
            changed = True
        elif parts[:2] == ['head', 'vr_follow']:
            ctl = getattr(self.session, 'head_ctl', None)
            if ctl is not None:
                ctl.cfg = cfg.head.vr_follow
                changed = True
        return changed

def _handler_factory(state: PanelState):

    class Handler(BaseHTTPRequestHandler):
        server_version = 'TeleopPanel/1.0'

        def log_message(self, fmt, *args):
            pass

        def _send(self, code: int, payload, ctype='application/json'):
            body = payload if isinstance(payload, bytes) else json.dumps(payload).encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ('/', '/index.html'):
                return self._send(200, PANEL_HTML.encode(), 'text/html; charset=utf-8')
            if path == '/api/state':
                return self._send(200, state.snapshot())
            return self._send(404, {'error': 'not found'})

        def do_POST(self):
            path = urlparse(self.path).path
            try:
                length = int(self.headers.get('Content-Length') or 0)
                body = json.loads(self.rfile.read(length) or b'{}')
            except Exception as exc:
                return self._send(400, {'error': f'bad JSON: {exc}'})
            if path == '/api/head/mode':
                return self._send(200, state.set_head_mode(str(body.get('mode', ''))))
            if path == '/api/head/presence':
                ctl = getattr(state.session, 'head_ctl', None) if state.session else None
                if ctl is None:
                    return self._send(200, {'ok': False, 'error': 'no head controller'})
                ctl.set_presence(bool(body.get('present')))
                return self._send(200, {'ok': True, 'present': ctl.operator_present})
            if path == '/api/head/action':
                return self._send(200, state.head_action(str(body.get('action', ''))))
            if path == '/api/config':
                key, value = (body.get('key'), body.get('value'))
                if not isinstance(key, str):
                    return self._send(400, {'error': 'key must be a string'})
                try:
                    result = state.set_config(key, value, force=bool(body.get('force')))
                except Exception as exc:
                    return self._send(500, {'ok': False, 'error': str(exc)})
                return self._send(result.get('code', 200 if result.get('ok') else 400), result)
            return self._send(404, {'error': 'not found'})
    return Handler

def serve(state: PanelState, port: int=DEFAULT_PORT, host: str='0.0.0.0'):
    try:
        httpd = ThreadingHTTPServer((host, port), _handler_factory(state))
    except OSError as exc:
        print(f'  [panel] not started on {host}:{port}: {exc}', flush=True)
        return None
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    print(f'  panel on http://{host}:{port}  (workspace + head modes)', flush=True)
    return httpd
PANEL_HTML = '<!doctype html>\n<meta charset="utf-8"><title>Teleop workspace + head</title>\n<style>\n\n.sl{display:flex;align-items:center;gap:8px}\n.sl input[type=range]{flex:1;min-width:90px;accent-color:#4ea1c8;height:22px;margin:0}\n.sl output{font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:12px;min-width:52px;\n  text-align:right;font-variant-numeric:tabular-nums}\n.sl output.dirty{color:#e0a33a;font-weight:600}\n \n :root{--bg:#FAF9F5;--card:#FFFFFF;--fg:#1F1E1D;--dim:#87867F;--line:#E8E5DC;\n       --ok:#7D9B76;--clip:#C0553D;--warn:#B8860B;--acc:#D97757;--code:#F0EEE6}\n @media (prefers-color-scheme: dark){\n  :root{--bg:#262624;--card:#30302E;--fg:#F5F4EF;--dim:#A6A39A;--line:#3E3D39;\n        --ok:#8FAE88;--clip:#E08B72;--warn:#D4A94F;--acc:#D97757;--code:#1F1E1D}}\n *{box-sizing:border-box}\n body{margin:0;background:var(--bg);color:var(--fg);\n      font:14px/1.55 ui-sans-serif,-apple-system,"Segoe UI",sans-serif}\n header{padding:18px 24px 14px;display:flex;gap:14px;align-items:center;flex-wrap:wrap}\n h1{font:600 20px/1.2 ui-serif,Georgia,"Times New Roman",serif;margin:0;letter-spacing:.01em}\n h1 em{color:var(--acc);font-style:normal}\n .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(370px,1fr));gap:14px;padding:0 24px 24px}\n .card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:16px 18px;\n       min-width:0;box-shadow:0 1px 2px rgba(0,0,0,.04)}\n .card h2{font:600 15px/1.2 ui-serif,Georgia,serif;margin:0 0 12px;color:var(--fg)}\n table{width:100%;border-collapse:collapse;font-size:13px}\n td{padding:3px 0;white-space:nowrap}\n td.k{color:var(--dim)} td.v{text-align:right;font-variant-numeric:tabular-nums;\n      font-family:ui-monospace,SFMono-Regular,Menlo,monospace}\n .ok{color:var(--ok)} .clip{color:var(--clip);font-weight:600} .warn{color:var(--warn)} .dim{color:var(--dim)}\n svg{width:100%;height:auto;display:block;background:var(--code);border-radius:10px;margin-top:10px}\n button{background:var(--card);color:var(--fg);border:1px solid var(--line);border-radius:9px;\n        padding:7px 13px;font:500 13px/1 inherit;font-family:inherit;cursor:pointer;\n        transition:border-color .15s, background .15s}\n button:hover{border-color:var(--acc)}\n button.on{background:var(--acc);color:#fff;border-color:var(--acc)}\n button:disabled{opacity:.4;cursor:not-allowed}\n .row{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px;align-items:center}\n input{background:var(--code);color:var(--fg);border:1px solid var(--line);border-radius:7px;\n       padding:5px 7px;width:76px;font:13px ui-monospace,Menlo,monospace;text-align:right}\n input:focus{outline:none;border-color:var(--acc)}\n .note{color:var(--dim);font-size:12px;margin-top:10px;line-height:1.5}\n .note.clip{color:var(--clip)} .note.warn{color:var(--warn)}\n .pill{display:inline-block;padding:1px 9px;border-radius:999px;font-size:12px;border:1px solid var(--line)}\n .pill.ok{color:var(--ok)} .pill.warn{color:var(--warn)}\n code,.dim code{background:var(--code);padding:1px 5px;border-radius:5px;\n      font:12px ui-monospace,Menlo,monospace}\n</style>\n<header>\n <h1>Teleop <em>workspace &amp; head</em></h1>\n <span id="conn" class="dim">connecting…</span>\n <span id="cfgpath" class="dim"></span>\n <button id="langbtn" style="margin-left:auto">EN</button>\n</header>\n<div class="grid" id="grid"></div>\n<script>\nconst $=(s,r=document)=>r.querySelector(s);\nlet S=null;\nconst fmt=(v,d=3)=>v==null?\'—\':(+v).toFixed(d);\nconst cm=(v)=>v==null?\'—\':(v*100).toFixed(1)+\' cm\';\n\nlet LANG=localStorage.getItem(\'panel_lang\')||\'zh\';\nconst T={\n en:{left_arm:\'Left arm\',right_arm:\'Right arm\',no_data:\'no data yet\',homing:\'HOMING\',\n  pose_old:(s)=>`POSE ${s}s OLD (no VR data)`,\n  raw:\'raw VR target\',boxed:\'after box clamp\',reached:\'after reach clamp\',final:\'final command\',\n  xclamp:\'X clamp\',yclamp:\'Y clamp\',zclamp:\'Z clamp\',reach_clamp:\'reach clamp\',step_clamp:\'step clamp\',\n  clipped:\'CLIPPED\',okv:\'OK\',radius:\'radius / max\',zlim:\'z limits (live)\',\n  up:\'headroom up\',down:\'headroom down\',\n  legend:\'side view, sagittal plane. arc = max_reach_m · box = y/z limits · ● commanded · ○ raw target\',\n  head:\'Head\',status:\'status\',hmd:\'HMD data\',live:\'live\',none:\'NONE\',\n  hmd_yp:\'HMD yaw / pitch\',neutral_yp:\'neutral yaw / pitch\',cur_pt:\'current pan / tilt\',\n  tgt_pt:\'target pan / tilt\',pan_lim:\'pan limits\',tilt_lim:\'tilt limits\',\n  set_neutral:\'Set VR Neutral\',lock:\'Lock Workspace View\',release:\'Release Head\',recenter:\'Recenter\',\n  gain_pan:\'gain pan\',gain_tilt:\'tilt\',deadzone:\'deadzone°\',apply:\'Apply\',\n  saturated:\'HEAD SATURATED — the robot head is at its limit; your head is still turning. Pan is bounded by the Orbbec cable, not a stop.\',\n  standalone_why:"These are inactive because vr_teleop is not running — this panel is in standalone mode and can only read/edit the config file. The head servos (IDs 7/8) live on the LEFT arm\'s bus, so something has to be connected to that bus to drive them.",\n  headonly_hint:\'Head-only test, no arm motion at all:\',full_hint:\'Full teleop:\',\n  ws:\'Workspace config\',z:\'z\',reachk:\'reach\',smoothing:\'smoothing\',scale:\'scale (VR ratio)\',\n  max_step:\'max_step_m (critical)\',full_ext:\'arm full extension\',apply_ws:\'Apply workspace\',\n  live_note:\'teleop is RUNNING: workspace bounds, smoothing and head gains apply immediately. max_step_m and servo limits need teleop stopped.\',\n  file_note:\'teleop is not running — changes are saved to the file for the next start.\',\n  not_loaded:\' (NOT LOADED — built-in defaults)\',\n  conn_live:(s)=>`<span class="ok">live</span> · ${s.ticks} ticks · ${s.hmd_frames||0} HMD frames · scale ${s.scale}`,\n  conn_off:\'<span class="warn">teleop not running</span>\',unreachable:\'panel unreachable\',\n  mode_manual:\'MANUAL\',mode_vr:\'VR_FOLLOW\',mode_lock:\'WORKSPACE_LOCK\',\n  means:\'what these mean in motion\',\n  m_scale:(cm)=>`hand moves 10 cm → arm moves <b>${cm} cm</b>`,\n  m_speed:(v,hz)=>`arm speed capped at <b>${v} cm/s</b> (max_step × ${hz} Hz)`,\n  m_lag:(ms)=>`a small move settles in <b>~${ms} ms</b> (smoothing)`,\n  m_ext:(pct)=>`reach limit is <b>${pct}%</b> of full extension`,\n  m_ext_hi:\'— close to the IK singularity; torque is highest here\',\n  m_nolive:\'connect teleop to see scale and rate\'},\n zh:{left_arm:\'左臂\',right_arm:\'右臂\',no_data:\'暂无数据\',homing:\'归位中\',\n  pose_old:(s)=>`姿态是 ${s} 秒前的（无 VR 数据）`,\n  raw:\'VR 原始目标\',boxed:\'盒子钳制后\',reached:\'半径钳制后\',final:\'最终指令\',\n  xclamp:\'X 钳制\',yclamp:\'Y 钳制\',zclamp:\'Z 钳制\',reach_clamp:\'半径钳制\',step_clamp:\'步长钳制\',\n  clipped:\'已截断\',okv:\'正常\',radius:\'当前半径 / 上限\',zlim:\'z 限位（实时）\',\n  up:\'向上余量\',down:\'向下余量\',\n  legend:\'矢状面侧视图。弧线 = max_reach_m · 虚线框 = y/z 限位 · ● 实际指令 · ○ 手的原始目标\',\n  head:\'头部\',status:\'状态\',hmd:\'头显数据\',live:\'实时\',none:\'无\',\n  hmd_yp:\'头显 偏航 / 俯仰\',neutral_yp:\'基准 偏航 / 俯仰\',cur_pt:\'当前 pan / tilt\',\n  tgt_pt:\'目标 pan / tilt\',pan_lim:\'pan 限位\',tilt_lim:\'tilt 限位\',\n  set_neutral:\'设定 VR 基准\',lock:\'锁定工作区视角\',release:\'释放头部力矩\',recenter:\'重新居中\',\n  gain_pan:\'pan 增益\',gain_tilt:\'tilt\',deadzone:\'死区°\',apply:\'应用\',\n  saturated:\'头部已到限位 —— 你的头还在转，但机器人头停在极限。pan 的边界是 Orbbec 相机线缆，不是机械限位。\',\n  standalone_why:\'按钮不可用：vr_teleop 没在运行，本面板处于独立模式，只能读改配置文件。头部舵机（ID 7/8）挂在左臂总线上，必须有进程连着那条总线才能驱动它们。\',\n  headonly_hint:\'仅头部测试（手臂完全不动）：\',full_hint:\'完整遥操作：\',\n  ws:\'工作区配置\',z:\'z\',reachk:\'半径上限\',smoothing:\'平滑系数\',scale:\'比例 scale\',\n  max_step:\'max_step_m（关键参数）\',full_ext:\'手臂完全伸展\',apply_ws:\'应用工作区\',\n  live_note:\'teleop 运行中：工作区边界、平滑、头部增益即时生效；max_step_m 和舵机限位必须先停止 teleop。\',\n  file_note:\'teleop 未运行 —— 修改保存到文件，下次启动生效。\',\n  not_loaded:\'（未加载 —— 使用内置默认值）\',\n  conn_live:(s)=>`<span class="ok">运行中</span> · ${s.ticks} 拍 · ${s.hmd_frames||0} 帧头显数据 · scale ${s.scale}`,\n  conn_off:\'<span class="warn">teleop 未运行</span>\',unreachable:\'面板无响应\',\n  mode_manual:\'手动 MANUAL\',mode_vr:\'跟随头显 VR_FOLLOW\',mode_lock:\'锁定 WORKSPACE_LOCK\',\n  means:\'这些数字的实际手感\',\n  m_scale:(cm)=>`手移动 10 cm → 机械臂移动 <b>${cm} cm</b>`,\n  m_speed:(v,hz)=>`机械臂最快 <b>${v} cm/s</b>（max_step × ${hz} Hz）`,\n  m_lag:(ms)=>`小幅移动约 <b>${ms} ms</b> 到位（平滑造成）`,\n  m_ext:(pct)=>`半径上限是全伸展的 <b>${pct}%</b>`,\n  m_ext_hi:\'—— 已接近 IK 奇异点，此处力矩最大\',\n  m_nolive:\'启动 teleop 后才能显示比例和频率\'}};\nconst tr=(k,...a)=>{const v=(T[LANG]&&T[LANG][k])??T.en[k]??k;return typeof v===\'function\'?v(...a):v;};\nfunction setLang(l){LANG=l;localStorage.setItem(\'panel_lang\',l);$(\'#langbtn\').textContent=LANG===\'zh\'?\'EN\':\'中文\';tick();}\n\nconst L=(a)=>a.limits||{x:[-0.25,0.25],y:[0.05,0.35],z:[0,0.35],max_reach_m:0.235};\nfunction armCard(side,a,cfg){\n  const title=tr(side+\'_arm\');\n  if(!a||!a.raw) return `<div class="card"><h2>${title}</h2><div class="dim">${tr(\'no_data\')}</div></div>`;\n  const c=(f)=>f?\'clip\':\'ok\', t=(f)=>f?tr(\'clipped\'):tr(\'okv\');\n  const stale=a.debug_age_s!=null&&a.debug_age_s>2;\n  return `<div class="card"><h2>${title} ${a.homing?`<span class="warn">· ${tr(\'homing\')}</span>`:\'\'}\n    ${stale?`<span class="warn">· ${tr(\'pose_old\',a.debug_age_s)}</span>`:\'\'}</h2>\n  <table>\n   <tr><td class="k">${tr(\'raw\')}</td><td class="v">${fmt(a.raw.x)} ${fmt(a.raw.y)} ${fmt(a.raw.z)}</td></tr>\n   <tr><td class="k">${tr(\'boxed\')}</td><td class="v">${fmt(a.boxed.x)} ${fmt(a.boxed.y)} ${fmt(a.boxed.z)}</td></tr>\n   <tr><td class="k">${tr(\'reached\')}</td><td class="v">${fmt(a.reached.x)} ${fmt(a.reached.y)} ${fmt(a.reached.z)}</td></tr>\n   <tr><td class="k">${tr(\'final\')}</td><td class="v">${fmt(a.final&&a.final.x)} ${fmt(a.final&&a.final.y)} ${fmt(a.final&&a.final.z)}</td></tr>\n   <tr><td class="k">${tr(\'xclamp\')}</td><td class="v ${c(a.box_clipped.x)}">${t(a.box_clipped.x)}</td></tr>\n   <tr><td class="k">${tr(\'yclamp\')}</td><td class="v ${c(a.box_clipped.y)}">${t(a.box_clipped.y)}</td></tr>\n   <tr><td class="k">${tr(\'zclamp\')}</td><td class="v ${c(a.box_clipped.z)}">${t(a.box_clipped.z)}</td></tr>\n   <tr><td class="k">${tr(\'reach_clamp\')}</td><td class="v ${c(a.reach_clipped)}">${t(a.reach_clipped)}</td></tr>\n   <tr><td class="k">${tr(\'step_clamp\')}</td><td class="v ${c(a.step_clipped)}">${t(a.step_clipped)}</td></tr>\n   <tr><td class="k">${tr(\'radius\')}</td><td class="v">${fmt(a.radius_current)} / ${fmt(L(a).max_reach_m)}</td></tr>\n   <tr><td class="k">${tr(\'zlim\')}</td><td class="v">${fmt(L(a).z[0])} … ${fmt(L(a).z[1])}</td></tr>\n   <tr><td class="k">${tr(\'up\')}</td><td class="v ${a.headroom_up_m<0.01?\'clip\':\'\'}">${cm(a.headroom_up_m)}</td></tr>\n   <tr><td class="k">${tr(\'down\')}</td><td class="v ${a.headroom_down_m<0.01?\'clip\':\'\'}">${cm(a.headroom_down_m)}</td></tr>\n  </table>${sideView(a)}\n  <div class="note">${tr(\'legend\')}</div></div>`;\n}\n\nfunction sideView(a){\n  const W=320,H=200,PADL=34,PADB=26, ymax=0.30, zmin=-0.20, zmax=0.30;\n  const X=(y)=>PADL+(y/ymax)*(W-PADL-8), Y=(z)=>H-PADB-((z-zmin)/(zmax-zmin))*(H-PADB-8);\n  const R=L(a).max_reach_m, box={y:L(a).y,z:L(a).z};\n  let arc=\'\';\n  for(let i=0;i<=48;i++){const th=-Math.PI/2+i*(Math.PI)/48; const y=R*Math.cos(th), z=R*Math.sin(th);\n    if(y>=0) arc+=`${arc?\'L\':\'M\'}${X(y).toFixed(1)},${Y(z).toFixed(1)}`;}\n  const bx=X(box.y[0]),bw=X(Math.min(box.y[1],ymax))-X(box.y[0]);\n  const by=Y(Math.min(box.z[1],zmax)),bh=Y(box.z[0])-Y(Math.min(box.z[1],zmax));\n  const cur=a.final||a.reached, raw=a.raw;\n  return `<svg viewBox="0 0 ${W} ${H}">\n   <line x1="${PADL}" y1="${Y(0)}" x2="${W-8}" y2="${Y(0)}" stroke="var(--line)"/>\n   <line x1="${X(0)}" y1="8" x2="${X(0)}" y2="${H-PADB}" stroke="var(--line)"/>\n   <text x="4" y="${Y(0)+4}" fill="var(--dim)" font-size="9">z=0</text>\n   <text x="4" y="${Y(0.2)+4}" fill="var(--dim)" font-size="9">+.20</text>\n   <text x="4" y="${Y(-0.1)+4}" fill="var(--dim)" font-size="9">-.10</text>\n   <text x="${X(0.25)}" y="${H-8}" fill="var(--dim)" font-size="9">y=.25</text>\n   <rect x="${bx}" y="${by}" width="${bw}" height="${bh}" fill="none" stroke="var(--dim)" stroke-dasharray="3 3"/>\n   <path d="${arc}" fill="none" stroke="${a.reach_clipped?\'var(--clip)\':\'var(--ok)\'}" stroke-width="1.5"/>\n   <circle cx="${X(raw.y)}" cy="${Y(raw.z)}" r="4" fill="none" stroke="var(--warn)"/>\n   <circle cx="${X(cur.y)}" cy="${Y(cur.z)}" r="4" fill="var(--acc)"/>\n  </svg>`;\n}\n\nfunction headCard(h,cfg){\n  if(!h) return `<div class="card"><h2>${tr(\'head\')}</h2>\n    <div class="row">\n     <button disabled>${tr(\'mode_manual\')}</button><button disabled>${tr(\'mode_vr\')}</button><button disabled>${tr(\'mode_lock\')}</button>\n    </div>\n    <div class="row">\n     <button disabled>${tr(\'set_neutral\')}</button><button disabled>${tr(\'lock\')}</button>\n     <button disabled>${tr(\'release\')}</button><button disabled>${tr(\'recenter\')}</button>\n    </div>\n    <div class="note warn">${tr(\'standalone_why\')}</div>\n    <div class="note">${tr(\'headonly_hint\')}<br>\n     <span class="dim">python vr_teleop.py --auto-ports --head-only</span><br>\n     ${tr(\'full_hint\')}<br>\n     <span class="dim">python vr_teleop.py --auto-ports --scale 0.6</span></div>\n    </div>`;\n  const sat=h.pan_saturated||h.tilt_saturated;\n  const st=h.status===\'OK\'?\'ok\':(h.status===\'LOCKED\'?\'warn\':\'clip\');\n  const lbl={MANUAL:tr(\'mode_manual\'),VR_FOLLOW:tr(\'mode_vr\'),WORKSPACE_LOCK:tr(\'mode_lock\')};\n  const btn=(m)=>`<button class="${h.mode===m?\'on\':\'\'}" onclick="mode(\'${m}\')">${lbl[m]}</button>`;\n  return `<div class="card"><h2>${tr(\'head\')}</h2>\n  <div class="row">${btn(\'MANUAL\')}${btn(\'VR_FOLLOW\')}${btn(\'WORKSPACE_LOCK\')}</div>\n  <table style="margin-top:10px">\n   <tr><td class="k">${tr(\'status\')}</td><td class="v ${st}">${h.status}</td></tr>\n   <tr><td class="k">${tr(\'hmd\')}</td><td class="v ${h.hmd_fresh?\'ok\':\'clip\'}">${h.hmd_fresh?tr(\'live\'):tr(\'none\')}</td></tr>\n   <tr><td class="k">${tr(\'hmd_yp\')}</td><td class="v">${fmt(h.hmd_yaw,1)} / ${fmt(h.hmd_pitch,1)}</td></tr>\n   <tr><td class="k">${tr(\'neutral_yp\')}</td><td class="v">${fmt(h.neutral_yaw,1)} / ${fmt(h.neutral_pitch,1)}</td></tr>\n   <tr><td class="k">${tr(\'cur_pt\')}</td><td class="v">${fmt(h.current_pan,0)} / ${fmt(h.current_tilt,0)}</td></tr>\n   <tr><td class="k">${tr(\'tgt_pt\')}</td><td class="v">${fmt(h.target_pan,0)} / ${fmt(h.target_tilt,0)}</td></tr>\n   <tr><td class="k">${tr(\'pan_lim\')}</td><td class="v ${h.pan_saturated?\'clip\':\'\'}">${h.pan_limits.join(\' … \')}</td></tr>\n   <tr><td class="k">${tr(\'tilt_lim\')}</td><td class="v ${h.tilt_saturated?\'clip\':\'\'}">${h.tilt_limits.join(\' … \')}</td></tr>\n  </table>\n  <div class="row">\n   <button onclick="act(\'set_neutral\')">${tr(\'set_neutral\')}</button>\n   <button onclick="act(\'lock\')">${tr(\'lock\')}</button>\n   <button onclick="act(\'release\')">${tr(\'release\')}</button>\n   <button onclick="act(\'recenter\')">${tr(\'recenter\')}</button>\n  </div>\n  <div class="row" style="align-items:center">\n   <span class="dim">${tr(\'gain_pan\')}</span><input id="gp" value="${h.gain_pan}">\n   <span class="dim">${tr(\'gain_tilt\')}</span><input id="gt" value="${h.gain_tilt}">\n   <span class="dim">${tr(\'deadzone\')}</span><input id="dz" value="${h.deadzone_deg}">\n   <button onclick="cfg2()">${tr(\'apply\')}</button>\n  </div>\n  ${sat?`<div class="note clip">${tr(\'saturated\')}</div>`:\'\'}\n  </div>`;\n}\n\nfunction slider(id,val,min,max,step,fmtf){\n  const f=fmtf||((v)=>(+v).toFixed(2));\n  return `<span class="sl">\n    <input type="hidden" id="${id}" value="${val}">\n    <input type="range" min="${min}" max="${max}" step="${step}" value="${val}"\n           oninput="sl_(this,\'${id}\')" data-fmt="${f(val)}">\n    <output id="o_${id}">${f(val)}</output></span>`;\n}\nfunction sl_(r,id){\n  const v=r.value; document.getElementById(id).value=v;\n  const o=document.getElementById(\'o_\'+id);\n  o.textContent=(+v).toFixed(id===\'sm\'||id===\'sc\'?2:3);\n  o.classList.add(\'dirty\');\n  if(S&&S.config) $(\'#means\').innerHTML=meansInner(S.config,true);\n}\n\nfunction meansBlock(c,live){ return `<div class="note" id="means">${meansInner(c,live)}</div>`; }\nfunction meansInner(c,live){\n  const s=S&&S.session, rows=[];\n  const pend=(id,fb)=>{const e=document.getElementById(id); return e&&e.value!==\'\'?+e.value:fb;};\n  const scale=pend(\'sc\', s&&s.scale), smoothing=pend(\'sm\', c.motion.smoothing);\n  if(scale!=null) rows.push(tr(\'m_scale\',(10*scale).toFixed(1)));\n  if(s&&s.rate_hz) rows.push(tr(\'m_speed\',(c.motion.max_step_m*s.rate_hz*100).toFixed(0), s.rate_hz));\n  const a=smoothing;\n  if(s&&s.rate_hz&&a>0&&a<1) rows.push(tr(\'m_lag\',(Math.log(0.1)/Math.log(1-a)/s.rate_hz*1000).toFixed(0)));\n  const R=Math.max(pend(\'mr_left\',c.arms.left.max_reach_m), pend(\'mr_right\',c.arms.right.max_reach_m)),\n        F=c.full_extension_m;\n  if(F){ const pct=(R/F*100); rows.push(tr(\'m_ext\',pct.toFixed(0)) + (pct>92?\' <span class="warn">\'+tr(\'m_ext_hi\')+\'</span>\':\'\')); }\n  if(!rows.length) return `<span class="dim">${tr(\'m_nolive\')}</span>`;\n  return `<b>${tr(\'means\')}</b><br>${rows.join(\'<br>\')}`;\n}\n\nfunction cfgCard(c,live){\n  const side=(s)=>tr(s+\'_arm\');\n  const arm=(s)=>`<tr><td class="k">${side(s)} ${tr(\'z\')}</td><td class="v"><input id="z0_${s}" value="${c.arms[s].z[0]}"> <input id="z1_${s}" value="${c.arms[s].z[1]}"></td></tr>\n  <tr><td class="k">${side(s)} ${tr(\'reachk\')}</td><td class="v">${slider(\'mr_\'+s,c.arms[s].max_reach_m,0.05,(c.full_extension_m-0.005).toFixed(3),0.005,(v)=>(+v).toFixed(3))}</td></tr>`;\n  return `<div class="card"><h2>${tr(\'ws\')}</h2>\n  <table>${arm(\'left\')}${arm(\'right\')}\n   <tr><td class="k">${tr(\'scale\')}</td><td class="v">${slider(\'sc\',(S&&S.session&&S.session.scale)??c.motion.scale,0.05,2,0.05)}</td></tr>\n   <tr><td class="k">${tr(\'smoothing\')}</td><td class="v">${slider(\'sm\',c.motion.smoothing,0.02,1,0.02)}</td></tr>\n   <tr><td class="k dim">${tr(\'max_step\')}</td><td class="v dim">${c.motion.max_step_m}</td></tr>\n   <tr><td class="k dim">${tr(\'full_ext\')}</td><td class="v dim">${fmt(c.full_extension_m,4)}</td></tr>\n  </table>\n  <div class="row"><button onclick="cfg1()">${tr(\'apply_ws\')}</button></div>\n  ${meansBlock(c,live)}\n  <div class="note">${live?tr(\'live_note\'):tr(\'file_note\')}</div>\n  ${(c.warnings||[]).map(w=>`<div class="note clip">! ${w}</div>`).join(\'\')}\n  <div class="note">${c.path}${c.loaded_from_file?\'\':tr(\'not_loaded\')}</div></div>`;\n}\n\nasync function post(url,body){const r=await fetch(url,{method:\'POST\',headers:{\'Content-Type\':\'application/json\'},body:JSON.stringify(body)});\n const j=await r.json(); if(!j.ok&&j.error) alert(j.error); return j;}\nconst mode=(m)=>post(\'/api/head/mode\',{mode:m}).then(tick);\nconst act=(a)=>post(\'/api/head/action\',{action:a}).then(tick);\nasync function cfg1(){\n for(const s of [\'left\',\'right\']){\n  await post(\'/api/config\',{key:`arms.${s}.z`,value:[+$(\'#z0_\'+s).value,+$(\'#z1_\'+s).value]});\n  await post(\'/api/config\',{key:`arms.${s}.max_reach_m`,value:+$(\'#mr_\'+s).value});}\n await post(\'/api/config\',{key:\'motion.smoothing\',value:+$(\'#sm\').value});\n await post(\'/api/config\',{key:\'motion.scale\',value:+$(\'#sc\').value}); tick();}\nasync function cfg2(){\n await post(\'/api/config\',{key:\'head.vr_follow.gain_pan\',value:+$(\'#gp\').value});\n await post(\'/api/config\',{key:\'head.vr_follow.gain_tilt\',value:+$(\'#gt\').value});\n await post(\'/api/config\',{key:\'head.vr_follow.deadzone_deg\',value:+$(\'#dz\').value}); tick();}\n\nasync function tick(){\n try{const r=await fetch(\'/api/state\'); S=await r.json();}catch(e){$(\'#conn\').textContent=tr(\'unreachable\');return;}\n if(!S||!S.config){\n   $(\'#conn\').textContent=tr(\'conn_off\');\n   $(\'#grid\').innerHTML=`<div class="card"><h2>${LANG===\'zh\'?\'teleop 已停止\':\'teleop has stopped\'}</h2>\n     <div class="note">${LANG===\'zh\'\n       ? \'这个面板属于 teleop 进程，它一停这页就没有数据了。回控制台点 ▶ 启动 VR teleop，本页会自动接上。\'\n       : \'This panel belongs to the teleop process; with it stopped there is nothing to show. Start VR teleop from the console and this page reconnects by itself.\'}</div>\n     <div class="note clip">${(S&&S.error)||\'\'}</div></div>`;\n   return;\n }\n const s=S.session, c=S.config;\n $(\'#conn\').innerHTML=S.live?tr(\'conn_live\',s):tr(\'conn_off\');\n $(\'#cfgpath\').textContent=\'\';\n const arms=(s&&s.arms)||{};\n if(document.activeElement&&document.activeElement.tagName===\'INPUT\')return;\n try {\n   $(\'#grid\').innerHTML=armCard(\'left\',arms.left,c)+armCard(\'right\',arms.right,c)+headCard(s&&s.head,c)+cfgCard(c,S.live);\n } catch(e) {\n   $(\'#grid\').innerHTML = `<div class="card"><h2 class="clip">render error</h2><pre style="white-space:pre-wrap;font-size:12px">${(e&&e.stack)||e}</pre></div>`;\n }\n}\n$(\'#langbtn\').textContent=LANG===\'zh\'?\'EN\':\'中文\';\n$(\'#langbtn\').onclick=()=>setLang(LANG===\'zh\'?\'en\':\'zh\');\ntick(); setInterval(tick,300);\n</script>\n'

def _cli() -> int:
    import argparse
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--port', type=int, default=DEFAULT_PORT)
    p.add_argument('--host', default='0.0.0.0')
    args = p.parse_args()
    state = PanelState()
    for w in state.cfg.warnings:
        print(f'  [config] {w}')
    httpd = serve(state, args.port, args.host)
    if httpd is None:
        return 1
    print('  standalone mode: config only, no live telemetry. Ctrl-C to stop.')
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        print('\n  stopped')
    return 0
if __name__ == '__main__':
    raise SystemExit(_cli())
