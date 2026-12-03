"""Turns camera pictures into April tag detections for the scanner.

Trimmed copy of "Code for April Tag/.../AVR/backend/flows/vision_pipeline.py": the
frame-worker logic is the same (newest picture only, a slow picture is skipped and
never queues up behind the camera, VISION_FPS cap, analysis width, scale-back of the
boxes), but only the April tag mode is kept - no mission images, no overlay boxes -
so the camera display on the dashboard stays exactly as it was.

The camera pictures already arrive over rosbridge: TelemetryUI hands every one to
`submit()` (it still shows the picture itself). Detection only runs while "Enable
April Tag Scanning" is ticked, so an unticked scanner costs nothing.

Needs OpenCV (py -m pip install opencv-contrib-python numpy). Without it, or with
AVR_VISION=0, this does nothing and the scanner uses the drone's own detections.
"""
import base64
import os
import threading
import time

VISION_FPS = 10.0            # cap analysis work (the other project's config.py value)
VISION_WIDTH = 1280          # lower only if measured detection speed is too slow
ENABLE_VISION = os.environ.get("AVR_VISION", "1") != "0"


class VisionPipeline:
    name = "Vision"

    def __init__(self, ctx, scanner):
        self.ctx = ctx
        self.scanner = scanner
        self.fps = VISION_FPS
        self.width = VISION_WIDTH
        self._frame = None                  # newest frame only
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._det = None
        self.ready = False                  # detector loaded and running
        self.last_result = 0.0              # monotonic time of the last detection pass

    @property
    def fresh(self):
        """True while this pipeline is producing results (then the drone's own feed is ignored)."""
        return self.ready and (time.monotonic() - self.last_result) < 3.0

    # -- called by TelemetryUI for every camera frame --------------------
    def submit(self, b64_jpeg):
        """Queue the newest picture for tag detection. False = not taken. The caller
        shows the picture either way."""
        if not self.ready or not self.scanner.enabled:
            return False
        with self._lock:
            self._frame = b64_jpeg
        self._wake.set()
        return True

    def start(self):
        if not ENABLE_VISION:
            print("[vision] laptop-side tag detection is OFF (AVR_VISION=0); "
                  "using the drone's own tag detections")
            return
        try:
            from vision.tag_detector import TagDetector
            self._det = TagDetector()
        except Exception as exc:
            print(f"[vision] OFF - {type(exc).__name__}: {exc}. Install OpenCV with "
                  f"'py -m pip install opencv-contrib-python numpy'. Using the drone's own "
                  f"tag detections meanwhile.")
            return
        self.ready = True
        print(f"[vision] April tag detection ON (laptop, OpenCV tag36h11, {self.fps:g} pictures/s, "
              f"{self.width}px analysis)")
        threading.Thread(target=self._worker, daemon=True).start()

    def _worker(self):
        from vision.tag_detector import decode_jpeg
        period = 1.0 / max(0.5, self.fps)
        while not self._stop.is_set():
            self._wake.wait(1.0)
            self._wake.clear()
            with self._lock:
                frame, self._frame = self._frame, None
            if not frame:
                continue
            t0 = time.monotonic()
            try:
                gray = decode_jpeg(base64.b64decode(frame))
                if gray is None:
                    continue
                self._dispatch(gray)
            except Exception as exc:        # one bad frame must not kill the loop
                print(f"[vision] frame dropped: {type(exc).__name__}: {exc}")
            # hold the configured rate; the newest frame wins when we come back
            slack = period - (time.monotonic() - t0)
            if slack > 0:
                self._stop.wait(slack)

    def _dispatch(self, gray):
        import cv2
        h, w = gray.shape[:2]
        scale = min(1.0, self.width / w)
        view = gray if scale == 1.0 else cv2.resize(gray, None, fx=scale, fy=scale)
        tags = self._det.april_tags(view)
        if scale != 1.0:
            for detection in tags:
                detection["bbox"] = [round(v / scale) for v in detection["bbox"]]
                detection["side"] /= scale
                detection["center"] = [v / scale for v in detection["center"]]
                detection["corners"] = [[v / scale for v in p] for p in detection["corners"]]
        self.last_result = time.monotonic()
        self.scanner.on_apriltag({"detections": tags, "w": w, "h": h, "_navigation_source": "laptop"})

    def stop(self):
        self.ready = False
        self._stop.set()
        self._wake.set()
