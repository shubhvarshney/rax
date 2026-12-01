"""Colour cameras over V4L2 (OpenCV), e.g. the RGB node of an Intel RealSense.

One grab thread per camera keeps the newest RGB frame with its capture time; the
backend's observations and the live recording both read that frame, so each camera is
opened once per robot service. No depth: a RealSense's depth needs its own SDK
(pyrealsense2), which this branch does not wire yet.

Find the colour node of each camera with `scripts/wuji_find_cameras.py` (a RealSense
exposes several /dev/video nodes; the colour one offers the YUYV format).
"""
from __future__ import annotations

import threading
import time

import numpy as np

BAD_READS_BEFORE_REOPEN = 30
REOPEN_EVERY_S = 10.0


class V4l2Camera:
    def __init__(self, device, *, width=640, height=480, fps=15):
        import cv2 as cv
        self.cv, self.device = cv, str(device)
        self.width, self.height, self.fps = int(width), int(height), int(fps)
        self.lock = threading.Lock()
        self.latest = None      # (capture time s, rgb uint8 HxWx3, None)
        self.error = None
        self.bad_reads, self.reopened_at = 0, 0.0
        self.capture = self._open()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._loop, name=f'camera-{self.device}', daemon=True)
        self.thread.start()

    def _open(self):
        cv = self.cv
        capture = cv.VideoCapture(self.device, cv.CAP_V4L2)
        if not capture.isOpened():
            raise RuntimeError(f'cannot open camera {self.device}; is it the colour node and free?')
        capture.set(cv.CAP_PROP_FOURCC, cv.VideoWriter_fourcc(*'YUYV'))
        capture.set(cv.CAP_PROP_FRAME_WIDTH, self.width)
        capture.set(cv.CAP_PROP_FRAME_HEIGHT, self.height)
        capture.set(cv.CAP_PROP_FPS, self.fps)
        capture.set(cv.CAP_PROP_BUFFERSIZE, 1)
        return capture

    def _loop(self):
        while not self.stop_event.is_set():
            ok, bgr = self.capture.read()
            if not ok or bgr is None:
                self._bad_read()
                continue
            self.bad_reads = 0
            rgb = np.ascontiguousarray(bgr[:, :, ::-1])
            with self.lock:
                self.latest = (time.time(), rgb, None)
            self.error = None

    def _bad_read(self):
        self.bad_reads += 1
        self.error = f'{self.bad_reads} failed reads in a row from {self.device}'
        time.sleep(0.05)
        if self.bad_reads < BAD_READS_BEFORE_REOPEN or time.monotonic() - self.reopened_at < REOPEN_EVERY_S:
            return
        self.reopened_at = time.monotonic()
        try:
            self.capture.release()
            self.capture = self._open()
        except Exception as exc:
            self.error = f'reopening {self.device} failed: {exc}'
            time.sleep(1.0)

    def read(self):
        """(capture time s, rgb, None) of the newest frame, or None before the first."""
        with self.lock:
            return self.latest

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=3)
        self.capture.release()