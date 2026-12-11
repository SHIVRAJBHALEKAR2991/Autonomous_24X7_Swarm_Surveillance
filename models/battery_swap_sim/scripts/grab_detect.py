"""Grab one frame from a gz camera topic, save it, and run ArUco DICT_4X4_50 detection on it."""
import sys
import threading

import cv2
import numpy as np
import gz.transport13 as transport
from gz.msgs10.image_pb2 import Image

topic, out_png = sys.argv[1], sys.argv[2]
got = threading.Event()
frame = {}


def on_image(msg: Image):
    if got.is_set():
        return
    img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
    frame['img'] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    got.set()


node = transport.Node()
if not node.subscribe(Image, topic, on_image):
    sys.exit(f"cannot subscribe to {topic}")
if not got.wait(30):
    sys.exit(f"no image on {topic} within 30 s")

img = frame['img']
cv2.imwrite(out_png, img)
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                   cv2.aruco.DetectorParameters())
corners, ids, _ = detector.detectMarkers(gray)
print(f"frame {img.shape[1]}x{img.shape[0]}, mean brightness {gray.mean():.0f}")
if ids is None:
    print("NO MARKER DETECTED")
else:
    for c, i in zip(corners, ids.ravel()):
        cx, cy = c[0].mean(axis=0)
        side = np.linalg.norm(c[0][0] - c[0][1])
        print(f"marker id {i}: centre ({cx:.0f}, {cy:.0f}) px, side {side:.0f} px")
