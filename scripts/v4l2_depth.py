#!/usr/bin/env python3
"""Read the Orbbec Gemini 335 Z16 depth stream with raw V4L2 ioctl and mmap. ctypes and numpy only.

Usage:
    python v4l2_depth.py
    from v4l2_depth import DepthCamera
with DepthCamera("/dev/video4") as cam:
    frame = cam.read()   # uint16 millimetres

Adapt before use:
    - The depth node number varies; find it with v4l2-ctl --list-devices.
"""
import ctypes
import fcntl
import mmap
import os
import numpy as np
V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_FIELD_NONE = 1

def fourcc(code):
    return sum((ord(c) << 8 * i for i, c in enumerate(code)))
V4L2_PIX_FMT_Z16 = fourcc('Z16 ')

class v4l2_pix_format(ctypes.Structure):
    _fields_ = [('width', ctypes.c_uint32), ('height', ctypes.c_uint32), ('pixelformat', ctypes.c_uint32), ('field', ctypes.c_uint32), ('bytesperline', ctypes.c_uint32), ('sizeimage', ctypes.c_uint32), ('colorspace', ctypes.c_uint32), ('priv', ctypes.c_uint32), ('flags', ctypes.c_uint32), ('ycbcr_enc', ctypes.c_uint32), ('quantization', ctypes.c_uint32), ('xfer_func', ctypes.c_uint32)]

class v4l2_format(ctypes.Structure):

    class _u(ctypes.Union):
        _fields_ = [('pix', v4l2_pix_format), ('raw', ctypes.c_uint8 * 200), ('_align', ctypes.c_uint64)]
    _fields_ = [('type', ctypes.c_uint32), ('fmt', _u)]

class v4l2_requestbuffers(ctypes.Structure):
    _fields_ = [('count', ctypes.c_uint32), ('type', ctypes.c_uint32), ('memory', ctypes.c_uint32), ('capabilities', ctypes.c_uint32), ('flags', ctypes.c_uint8), ('reserved', ctypes.c_uint8 * 3)]

class timeval(ctypes.Structure):
    _fields_ = [('tv_sec', ctypes.c_long), ('tv_usec', ctypes.c_long)]

class v4l2_timecode(ctypes.Structure):
    _fields_ = [('type', ctypes.c_uint32), ('flags', ctypes.c_uint32), ('frames', ctypes.c_uint8), ('seconds', ctypes.c_uint8), ('minutes', ctypes.c_uint8), ('hours', ctypes.c_uint8), ('userbits', ctypes.c_uint8 * 4)]

class v4l2_buffer(ctypes.Structure):

    class _m(ctypes.Union):
        _fields_ = [('offset', ctypes.c_uint32), ('userptr', ctypes.c_ulong), ('planes', ctypes.c_void_p), ('fd', ctypes.c_int32)]
    _fields_ = [('index', ctypes.c_uint32), ('type', ctypes.c_uint32), ('bytesused', ctypes.c_uint32), ('flags', ctypes.c_uint32), ('field', ctypes.c_uint32), ('timestamp', timeval), ('timecode', v4l2_timecode), ('sequence', ctypes.c_uint32), ('memory', ctypes.c_uint32), ('m', _m), ('length', ctypes.c_uint32), ('reserved2', ctypes.c_uint32), ('request_fd', ctypes.c_int32)]

def _iowr(nr, size):
    return 3 << 30 | ord('V') << 8 | nr | size << 16

def _iow(nr, size):
    return 1 << 30 | ord('V') << 8 | nr | size << 16
VIDIOC_S_FMT = _iowr(5, ctypes.sizeof(v4l2_format))
VIDIOC_REQBUFS = _iowr(8, ctypes.sizeof(v4l2_requestbuffers))
VIDIOC_QUERYBUF = _iowr(9, ctypes.sizeof(v4l2_buffer))
VIDIOC_QBUF = _iowr(15, ctypes.sizeof(v4l2_buffer))
VIDIOC_DQBUF = _iowr(17, ctypes.sizeof(v4l2_buffer))
VIDIOC_STREAMON = _iow(18, ctypes.sizeof(ctypes.c_int))
VIDIOC_STREAMOFF = _iow(19, ctypes.sizeof(ctypes.c_int))

class DepthCamera:

    def __init__(self, device='/dev/video4', width=640, height=480, buffer_count=4):
        self.device, self.width, self.height = (device, width, height)
        self.buffer_count = buffer_count
        self.fd = None
        self.buffers = []
        self.streaming = False

    def open(self):
        self.fd = os.open(self.device, os.O_RDWR | os.O_NONBLOCK)
        fmt = v4l2_format()
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        fmt.fmt.pix.width = self.width
        fmt.fmt.pix.height = self.height
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_Z16
        fmt.fmt.pix.field = V4L2_FIELD_NONE
        fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt)
        self.width, self.height = (fmt.fmt.pix.width, fmt.fmt.pix.height)
        if fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_Z16:
            raise OSError(f'{self.device} did not accept Z16')
        req = v4l2_requestbuffers()
        req.count, req.type, req.memory = (self.buffer_count, V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP)
        fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
        for i in range(req.count):
            buf = v4l2_buffer()
            buf.index, buf.type, buf.memory = (i, V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP)
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)
            mm = mmap.mmap(self.fd, buf.length, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=buf.m.offset)
            self.buffers.append(mm)
            fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
        self.streaming = True
        return self

    def read(self, timeout_s=1.0):
        import select
        ready, _, _ = select.select([self.fd], [], [], timeout_s)
        if not ready:
            return None
        buf = v4l2_buffer()
        buf.type, buf.memory = (V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_MEMORY_MMAP)
        fcntl.ioctl(self.fd, VIDIOC_DQBUF, buf)
        raw = self.buffers[buf.index].read(self.width * self.height * 2)
        self.buffers[buf.index].seek(0)
        fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)
        return np.frombuffer(raw, dtype=np.uint16).reshape(self.height, self.width).copy()

    def close(self):
        if self.fd is None:
            return
        try:
            if self.streaming:
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
        except OSError:
            pass
        for mm in self.buffers:
            mm.close()
        self.buffers.clear()
        os.close(self.fd)
        self.fd = None
        self.streaming = False

    def __enter__(self):
        return self.open()

    def __exit__(self, *_):
        self.close()

def colourise(depth, near_mm=200, far_mm=4000):
    import cv2
    valid = depth > 0
    scaled = np.zeros(depth.shape, dtype=np.uint8)
    if valid.any():
        clipped = np.clip(depth.astype(np.float32), near_mm, far_mm)
        norm = (clipped - near_mm) / max(1.0, far_mm - near_mm)
        scaled = ((1.0 - norm) * 255).astype(np.uint8)
    coloured = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO)
    coloured[~valid] = 0
    return coloured
if __name__ == '__main__':
    with DepthCamera() as cam:
        print(f'streaming {cam.width}x{cam.height} Z16 from {cam.device}')
        for i in range(5):
            frame = cam.read()
            if frame is None:
                print(f'  frame {i}: timeout')
                continue
            v = frame[frame > 0]
            if v.size:
                print(f'  frame {i}: {frame.shape} {frame.dtype}  valid {100 * v.size / frame.size:.0f}%  range {v.min()}-{v.max()} mm  median {int(np.median(v))} mm')
            else:
                print(f'  frame {i}: all zero (nothing in range?)')
