"""April tag detector: finds tag36h11 AprilTags in a camera picture, on this laptop.

COPIED from "Code for April Tag/.../AVR/backend/vision/detector.py" (only the April
tag part: the constants, `_gray`, the ArUco setup from Detector.__init__, `april_tags`
and `decode_jpeg`, all unchanged). The mission-image detectors (ORB icons, bridge bars)
that live in that file are not included.

Runs on the LAPTOP, on the camera pictures that already arrive over rosbridge - the
drone needs no extra nodes, packages or CPU. Needs OpenCV (opencv-contrib-python).

Each detection is the same dict shape the drone's /apriltag_detections topic delivers,
plus a `bbox`:  {"id", "confidence", "bbox", "side", "center", "corners"}.
"""
import cv2
import numpy as np

APRILTAG_FAMILY = cv2.aruco.DICT_APRILTAG_36h11
# a blurred tag edge is a wide grey ramp; bigger threshold windows still find it
APRILTAG_WIN_MAX = 53        # OpenCV default 23
APRILTAG_WIN_STEP = 8        # OpenCV default 10


def _gray(img):
    """Detectors take grey; a colour frame (tests, fake camera) is converted once."""
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


class TagDetector:
    def __init__(self):
        params = cv2.aruco.DetectorParameters()
        params.adaptiveThreshWinSizeMax = APRILTAG_WIN_MAX
        params.adaptiveThreshWinSizeStep = APRILTAG_WIN_STEP
        self._aruco = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(APRILTAG_FAMILY), params)

    # -- April Tags ------------------------------------------------------
    def april_tags(self, img):
        gray = _gray(img)
        corners, ids, _ = self._aruco.detectMarkers(gray)
        scale = 1.0
        if ids is None:
            # half size halves the motion streak too; a quarter of the pixels, so cheap
            scale = 0.5
            corners, ids, _ = self._aruco.detectMarkers(
                cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA))
        out = []
        if ids is None:
            return out
        for c, i in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2) / scale
            x, y, w, h = cv2.boundingRect(pts.astype(np.int32))
            # side + centre from the corners: the bbox grows up to 1.41x when the tag turns,
            # and the route uses side as a ruler (known printed size -> metres per pixel)
            side = float(np.mean(np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)))
            out.append({"id": int(i), "confidence": 1.0, "bbox": [x, y, w, h],
                        "side": side, "center": pts.mean(axis=0).tolist(), "corners": pts.tolist()})
        return out


def decode_jpeg(data):
    """base64-less raw JPEG bytes -> greyscale ndarray, or None. Decoding
    straight to grey also skips the colour conversion work."""
    arr = np.frombuffer(data, np.uint8)
    return cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
