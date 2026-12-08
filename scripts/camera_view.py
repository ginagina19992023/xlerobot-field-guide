#!/usr/bin/env python3
"""Show all cameras in one Tk window, depth colourised; or list what is plugged in.

Usage:
    python camera_view.py
    python camera_view.py --list
    python camera_view.py --only depth

Adapt before use:
    - Camera map uses our /dev/v4l/by-path ports.
"""
import argparse
import queue
import sys
import threading
import time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
_BYPATH = '/dev/v4l/by-path/platform-3610000.usb-usb-0:{port}-video-index{idx}'
CAMERAS = [('left', _BYPATH.format(port='2.3.2:1.0', idx=0), 'usb'), ('right', _BYPATH.format(port='2.3.3:1.0', idx=0), 'usb'), ('colour', _BYPATH.format(port='2.3.1:1.4', idx=0), 'usb'), ('depth', _BYPATH.format(port='2.3.1:1.0', idx=0), 'depth')]
TARGET_FPS = 15
ASPECT = 4 / 3
MIN_CELL_W = 160
CHROME_H = 46

def grab_loop(name, device, kind, out, stop):
    import cv2
    from v4l2_depth import DepthCamera, colourise
    cam = None
    try:
        while not stop.is_set():
            try:
                if cam is None:
                    if not Path(device).exists():
                        raise OSError('not on USB - check the cable')
                    if kind == 'depth':
                        cam = DepthCamera(device).open()
                    else:
                        cam = cv2.VideoCapture(device, cv2.CAP_V4L2)
                        if not cam.isOpened():
                            raise OSError(f'cannot open {device}')
                        cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                        cam.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                        cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                if kind == 'depth':
                    depth = cam.read()
                    if depth is None:
                        continue
                    depth = np.where(depth >= 65535, 0, depth)
                    frame = colourise(depth)
                    valid = depth[depth > 0]
                    label = f'{int(np.median(valid))}mm median, {100 * valid.size / depth.size:.0f}% valid' if valid.size else 'no returns'
                else:
                    ok, frame = cam.read()
                    if not ok or frame is None:
                        raise OSError('read failed')
                    label = f'{frame.shape[1]}x{frame.shape[0]}'
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                try:
                    out.get_nowait()
                except queue.Empty:
                    pass
                out.put((frame, label, None))
            except Exception as e:
                try:
                    out.get_nowait()
                except queue.Empty:
                    pass
                out.put((None, None, str(e)))
                if cam is not None:
                    try:
                        cam.release() if kind != 'depth' else cam.close()
                    except Exception:
                        pass
                    cam = None
                time.sleep(1.0)
            time.sleep(1.0 / TARGET_FPS)
    finally:
        if cam is not None:
            try:
                cam.release() if kind != 'depth' else cam.close()
            except Exception:
                pass

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', help='show a single stream: left, right, colour or depth')
    ap.add_argument('--list', action='store_true', help='list cameras and exit')
    ap.add_argument('--cols', type=int, help='grid columns (default: 2, or 1 for a single stream)')
    ap.add_argument('--size', type=int, help='force cell width in pixels instead of fitting the screen')
    args = ap.parse_args()
    cams = [c for c in CAMERAS if not args.only or c[0] == args.only]
    if not cams:
        sys.exit(f"unknown stream '{args.only}'. Options: " + ', '.join((c[0] for c in CAMERAS)))
    if args.list:
        for name, device, kind in CAMERAS:
            exists = Path(device).exists()
            try:
                model = Path(f'/sys/class/video4linux/{Path(device).name}/name').read_text().strip()
            except OSError:
                model = '?'
            print(f"  {name:<8}{device:<15}{('present' if exists else 'MISSING'):<10}{model}")
        return 0
    import tkinter as tk
    from PIL import Image, ImageTk
    root = tk.Tk()
    root.title('XLeRobot cameras')
    root.configure(bg='#1a1a1a')
    cols = args.cols or (1 if len(cams) == 1 else 2)
    rows = (len(cams) + cols - 1) // cols
    screen_w, screen_h = (root.winfo_screenwidth(), root.winfo_screenheight())
    usable_w = int(screen_w * 0.9)
    usable_h = int(screen_h * 0.82)
    cell_w = max(MIN_CELL_W, min(usable_w // cols - 14, int((usable_h // rows - CHROME_H) * ASPECT)))
    if args.size:
        cell_w = args.size
    cell = [cell_w, int(cell_w / ASPECT)]
    win_w = cols * (cell[0] + 14)
    win_h = rows * (cell[1] + CHROME_H)
    root.geometry(f'{win_w}x{win_h}+0+0')
    root.minsize(cols * (MIN_CELL_W + 14), rows * (int(MIN_CELL_W / ASPECT) + CHROME_H))
    print(f'screen {screen_w}x{screen_h}, {cols} column(s) x {rows} row(s), cell {cell[0]}x{cell[1]}, window {win_w}x{win_h}')
    queues, threads, widgets = ({}, [], {})
    stop = threading.Event()
    for i, (name, device, kind) in enumerate(cams):
        col, row = (i % cols, i // cols)
        holder = tk.Frame(root, bg='#1a1a1a', padx=4, pady=4)
        holder.grid(row=row, column=col, sticky='nsew')
        tk.Label(holder, text=f'{name}  ({device})', fg='#dddddd', bg='#1a1a1a', font=('TkDefaultFont', 9, 'bold')).pack(anchor='w')
        canvas = tk.Label(holder, bg='#000000')
        canvas.pack(fill='both', expand=True)
        status = tk.Label(holder, text='starting...', fg='#888888', bg='#1a1a1a', font=('TkDefaultFont', 8))
        status.pack(anchor='w')
        widgets[name] = (canvas, status)
        q = queue.Queue(maxsize=1)
        queues[name] = q
        t = threading.Thread(target=grab_loop, args=(name, device, kind, q, stop), daemon=True)
        t.start()
        threads.append(t)
    for c in range(cols):
        root.grid_columnconfigure(c, weight=1)
    for r in range(rows):
        root.grid_rowconfigure(r, weight=1)

    def on_resize(event):
        if event.widget is not root or event.width < 100 or event.height < 100:
            return
        new_w = max(MIN_CELL_W, event.width // cols - 14)
        new_h = max(int(MIN_CELL_W / ASPECT), event.height // rows - CHROME_H)
        if new_w / ASPECT <= new_h:
            cell[0], cell[1] = (new_w, int(new_w / ASPECT))
        else:
            cell[0], cell[1] = (int(new_h * ASPECT), new_h)
    root.bind('<Configure>', on_resize)
    fps_count = {name: [0, time.time(), 0.0] for name, _, _ in cams}

    def refresh():
        for name, _, _ in cams:
            try:
                frame, label, error = queues[name].get_nowait()
            except queue.Empty:
                continue
            canvas, status = widgets[name]
            if error is not None:
                status.config(text=f'error: {error}', fg='#ff6666')
                canvas.config(image='')
                continue
            image = Image.fromarray(frame)
            if image.size != (cell[0], cell[1]):
                image = image.resize((cell[0], cell[1]), Image.BILINEAR)
            photo = ImageTk.PhotoImage(image)
            canvas.config(image=photo)
            canvas.image = photo
            c = fps_count[name]
            c[0] += 1
            if time.time() - c[1] >= 1.0:
                c[2] = c[0] / (time.time() - c[1])
                c[0], c[1] = (0, time.time())
            status.config(text=f'{label}   {c[2]:.0f} fps', fg='#88cc88')
        root.after(int(1000 / TARGET_FPS), refresh)

    def on_close():
        stop.set()
        root.destroy()
    root.protocol('WM_DELETE_WINDOW', on_close)
    root.after(100, refresh)
    print(f'Showing {len(cams)} stream(s). Close the window to stop.')
    try:
        root.mainloop()
    finally:
        stop.set()
        for t in threads:
            t.join(timeout=1.0)
    return 0
if __name__ == '__main__':
    sys.exit(main())
