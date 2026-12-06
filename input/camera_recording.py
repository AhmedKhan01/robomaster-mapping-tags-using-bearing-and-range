"""Record frames through an already-connected EP SDK owner. No robot motion."""
import csv
from pathlib import Path
import queue
import threading
import time


class CameraRecording:
    def __init__(self, ep, path, fps=20.):
        self.ep=ep
        self.path=Path(path)
        self.fps=fps
        self.stop_event=threading.Event()
        self.ready=threading.Event()
        self.thread=None
        self.error=None
        self.started=False
        self.frames=0

    def start(self):
        self.path.parent.mkdir(parents=True,exist_ok=True)
        if self.path.exists() or self.path.with_suffix('.frames.csv').exists():
            raise FileExistsError('Recording already exists: '+str(self.path))
        try:
            result=self.ep.camera.start_video_stream(display=False,resolution='720p')
            if result is False: raise RuntimeError('Camera stream startup failed')
            self.started=True
            self.thread=threading.Thread(target=self._loop,daemon=True)
            self.thread.start()
            if not self.ready.wait(8.):
                raise RuntimeError('No camera frame received before recording timeout')
            self.check()
            print('Camera recording started:',self.path)
            return self
        except BaseException:
            self.stop()
            raise

    def _loop(self):
        import cv2
        writer=None
        try:
            began=time.monotonic()
            latest=began
            with self.path.with_suffix('.frames.csv').open('x',newline='') as f:
                log=csv.writer(f)
                log.writerow(['frame_index','receipt_monotonic_s','elapsed_recording_s'])
                while not self.stop_event.is_set():
                    try:
                        frame=self.ep.camera.read_cv2_image(strategy='newest',timeout=.5)
                    except queue.Empty:
                        frame=None
                    now=time.monotonic()
                    if frame is None:
                        if now-latest>5.: raise RuntimeError('Camera stream stalled during recording')
                        self.stop_event.wait(.005)
                        continue
                    if frame.shape[:2]!=(720,1280):
                        raise ValueError('Recording requires the 1280x720 stream')
                    if writer is None:
                        writer=cv2.VideoWriter(str(self.path),cv2.VideoWriter_fourcc(*'MJPG'),self.fps,(1280,720))
                        if not writer.isOpened(): raise RuntimeError('Video writer failed: '+str(self.path))
                    writer.write(frame)
                    log.writerow([self.frames,now,now-began])
                    self.frames+=1
                    latest=now
                    if self.frames%20==0: f.flush()
                    self.ready.set()
        except BaseException as exc:
            if not self.stop_event.is_set(): self.error=exc
            self.ready.set()
        finally:
            if writer is not None: writer.release()

    def check(self):
        if self.error is not None:
            raise RuntimeError('Camera recording failed: '+str(self.error)) from self.error

    def stop(self):
        self.stop_event.set()
        if self.thread is not None: self.thread.join(timeout=3.)
        if self.started:
            try: self.ep.camera.stop_video_stream()
            except Exception: pass
            self.started=False
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=3.)
        if self.frames:
            print(f'Camera recording saved: {self.path} ({self.frames} frames)')
        if self.thread is not None and self.thread.is_alive():
            raise RuntimeError('Camera thread did not finish; video finalization is uncertain')
