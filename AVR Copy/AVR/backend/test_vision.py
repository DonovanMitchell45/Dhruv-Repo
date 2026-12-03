"""Checks for the April tag scanning: real OpenCV detection on generated AprilTag pictures.

Run: py test_vision.py     (needs opencv-contrib-python; skips itself if it isn't installed)
"""
import base64
import sys
import time

try:
    import cv2
    import numpy as np
except ImportError:
    print("SKIP: OpenCV not installed (py -m pip install opencv-contrib-python numpy)")
    sys.exit(0)

from context import Bus, FlowContext
from flows.april_tag import AprilTagScanner
from flows.vision_pipeline import VisionPipeline
from vision.tag_detector import TagDetector, decode_jpeg

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
COLOURS = ("yellow", "red", "green", "blue", "purple", "orange", "magenta")


def scene(tags=(), w=640, h=480, size=200, angle=0, blur=0, brightness=0, at=None):
    """A grey camera-ish picture with real tag36h11 tags on it (id -> centre `at[i]`)."""
    img = np.full((h, w), 140, np.uint8)
    img = np.clip(img.astype(np.int16) + np.random.default_rng(1).integers(-8, 8, (h, w)), 0, 255).astype(np.uint8)
    for n, tag_id in enumerate(tags):
        tag = cv2.aruco.generateImageMarker(DICT, tag_id, size)
        pad = size // 5
        tag = cv2.copyMakeBorder(tag, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)   # quiet zone
        if angle:
            m = cv2.getRotationMatrix2D((tag.shape[1] / 2, tag.shape[0] / 2), angle, 1)
            tag = cv2.warpAffine(tag, m, (tag.shape[1], tag.shape[0]), borderValue=255)
        cx, cy = (at[n] if at else (w // 2, h // 2))
        y0, x0 = cy - tag.shape[0] // 2, cx - tag.shape[1] // 2
        img[y0:y0 + tag.shape[0], x0:x0 + tag.shape[1]] = tag
    if blur:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    if brightness:
        img = np.clip(img.astype(np.int16) + brightness, 0, 255).astype(np.uint8)
    return img


def jpeg_b64(img, quality=85):
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return base64.b64encode(buf.tobytes()).decode()


det = TagDetector()
ids_of = lambda img: sorted(d["id"] for d in det.april_tags(img))

# -- 1. every tag in the table is found, and a blank picture finds nothing -------------------
for tag_id in range(7):
    found = det.april_tags(scene([tag_id]))
    assert [d["id"] for d in found] == [tag_id], (tag_id, found)
    cx, cy = found[0]["center"]
    assert abs(cx - 320) < 4 and abs(cy - 240) < 4, found[0]["center"]     # centre where we put it
    x, y, w, h = found[0]["bbox"]
    assert 150 < w < 260 and 150 < h < 260, found[0]["bbox"]
assert det.april_tags(scene([])) == []
print("PASS: all seven tags (ids 0-6) found in clean pictures, a blank picture finds nothing")

# -- 2. several tags in one picture ---------------------------------------------------------
two = scene([1, 3], size=140, at=[(180, 240), (460, 240)])
assert ids_of(two) == [1, 3], ids_of(two)
print("PASS: two tags in one picture are both found")

# -- 3. real-world degradation (what the OpenCV settings were tuned for) ------------------------
cases = {"rotated 30 deg": (2, scene([2], angle=30)),
         "rotated 75 deg": (5, scene([5], angle=75)),
         "small (70 px)": (4, scene([4], size=70)),
         "blurred": (6, scene([6], blur=2.5)),
         "dark": (3, scene([3], brightness=-70)),
         "bright": (1, scene([1], brightness=60))}
for label, (tag_id, img) in cases.items():
    assert ids_of(img) == [tag_id], (label, ids_of(img))
print("PASS: tags still found when rotated, small, blurred, dark or bright")

# -- 4. the JPEG round trip the camera really uses ------------------------------------------------
for quality in (90, 50):
    for tag_id in (0, 3, 6):
        gray = decode_jpeg(base64.b64decode(jpeg_b64(scene([tag_id]), quality)))
        assert ids_of(gray) == [tag_id], (quality, tag_id)
assert decode_jpeg(b"not a jpeg") is None
print("PASS: tags found after the camera's JPEG compression (quality 90 and 50)")


# -- 5. the whole pipeline: pictures in -> scanner -> LED ----------------------------------------------
class SpyFlash:
    def __init__(self):
        self.seen = []

    def flash(self, c):
        self.seen.append(c)


class Ros:
    def subscribe(self, *a, **k):
        pass


def rig():
    ctx = FlowContext(Bus())
    flash = SpyFlash()
    scanner = AprilTagScanner(ctx, Ros(), flash)
    pipe = VisionPipeline(FlowContext(ctx.bus), scanner)
    scanner.vision = pipe
    return scanner, pipe, flash


def feed(pipe, img, wait=0.45):
    pipe.submit(jpeg_b64(img)); time.sleep(wait)


import flows.april_tag as at
at.LED_SECONDS, at.ABSENT_RESET_S = 0.3, 0.2              # the real rule is 1 s / 0.5 s; shortened to keep the test quick
scanner, pipe, flash = rig()
assert pipe.submit(jpeg_b64(scene([1]))) is False                  # not started yet: not taken
pipe.start()
assert pipe.ready
assert pipe.submit(jpeg_b64(scene([1]))) is False                  # scanning is off: not taken (no work done)
time.sleep(0.3)
assert flash.seen == [] and not pipe.fresh

scanner.set_enabled(True)
feed(pipe, scene([4]), 0.15)
assert flash.seen == ["purple"] and scanner.ctx.bus.last["apriltag_status"] == "purple", flash.seen
time.sleep(0.4)
assert flash.seen == ["purple", "off"], flash.seen                 # lit for LED_SECONDS, then off
feed(pipe, scene([4]), 0.5)
assert flash.seen == ["purple", "off"], flash.seen                 # same tag still in view: stays off
feed(pipe, scene([0]), 0.15)
assert flash.seen[-1] == "yellow"                                  # a new colour lights at once
feed(pipe, scene([5], angle=20, blur=1.5), 0.15)
assert flash.seen[-3:] == ["off", "yellow", "orange"] and flash.seen.count("off") == 1   # switched, no off between
time.sleep(0.5)
assert flash.seen[-1] == "off" and flash.seen.count("off") == 2    # orange had its own full window, then off
feed(pipe, scene([1, 3], size=140, at=[(180, 240), (460, 240)]))   # two tags: no light
assert scanner.ctx.bus.last["apriltag_status"] == "multiple april tags detected"
assert flash.seen[-1] == "off" and len(flash.seen) == 5   # purple off yellow orange off: nothing new
feed(pipe, scene([]), 0.3); feed(pipe, scene([]), 0.3)             # nothing in view for > ABSENT_RESET_S
assert scanner.ctx.bus.last["apriltag_status"] == "no april tags detected"
feed(pipe, scene([5], angle=20, blur=1.5), 0.15)
assert flash.seen[-1] == "orange" and len(flash.seen) == 6         # the same tag again after it left = a new scan
assert pipe.fresh                                                  # producing results -> drone feed is ignored
scanner._on_drone_tags({"detections": [{"id": 2}]})
assert flash.seen[-1] == "orange"                                  # ...and it was
scanner.set_enabled(False)
assert flash.seen[-1] == "off" and scanner.ctx.bus.last["apriltag_status"] == "off"   # off while lit: off at once
n = len(flash.seen); feed(pipe, scene([3])); time.sleep(0.4); assert len(flash.seen) == n   # off: pictures are not even analysed
pipe.stop()
print("PASS: pictures -> detection -> scanner -> LED (and nothing while scanning is off)")

# -- 6. big pictures are analysed smaller and the boxes scaled back ------------------------------------
import flows.vision_pipeline as vp
old_width = vp.VISION_WIDTH
vp.VISION_WIDTH = 640
scanner, pipe, flash = rig()
got = []
scanner.on_apriltag = lambda payload: got.append(payload)
pipe.start(); scanner.ctx.set("aprilTagToggle", True)
big = scene([2], w=1920, h=1080, size=480, at=[(1200, 600)])
feed(pipe, big, 0.8)
assert got and got[-1]["w"] == 1920 and got[-1]["h"] == 1080
d = got[-1]["detections"][0]
assert d["id"] == 2 and abs(d["center"][0] - 1200) < 12 and abs(d["center"][1] - 600) < 12, d["center"]
assert 400 < d["bbox"][2] < 560, d["bbox"]                         # box is in the ORIGINAL picture's pixels
pipe.stop(); vp.VISION_WIDTH = old_width
print("PASS: a 1920x1080 picture is analysed smaller; boxes are scaled back to full size")

# -- 7. no OpenCV (or switched off): the scanner still works from the drone's feed ----------------------
scanner, pipe, flash = rig()
real = sys.modules.get("vision.tag_detector")
sys.modules["vision.tag_detector"] = None                          # makes "import" fail like a missing OpenCV
try:
    pipe.start()
finally:
    sys.modules["vision.tag_detector"] = real
assert not pipe.ready and not pipe.fresh
assert pipe.submit(jpeg_b64(scene([1]))) is False
scanner.set_enabled(True)
scanner._on_drone_tags({"detections": [{"id": 3}]})                # no laptop vision -> the drone's feed is used
assert flash.seen == ["blue"], flash.seen
scanner.set_enabled(False)
vp.ENABLE_VISION = False
scanner, pipe, flash = rig(); pipe.start()
assert not pipe.ready                                              # AVR_VISION=0
vp.ENABLE_VISION = True
print("PASS: without OpenCV (or AVR_VISION=0) the drone's own tag feed is used")

# -- 8. a stalled laptop detector hands back to the drone's feed ------------------------------------------
scanner, pipe, flash = rig(); pipe.start(); scanner.set_enabled(True)
feed(pipe, scene([1]))
assert pipe.fresh and flash.seen[0] == "red"
pipe.last_result -= 5                                              # no result for 5 s (camera stalled)
assert not pipe.fresh
scanner._on_drone_tags({"detections": [{"id": 3}]})
assert flash.seen[-1] == "blue"
pipe.stop()
print("PASS: if the laptop detector stalls, the drone's feed takes over")

print("PASS: all vision self-checks")
