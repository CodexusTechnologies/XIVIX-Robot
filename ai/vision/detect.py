#!/usr/bin/env python3
"""Face and coloured-object detection with OpenCV, used by the companion app or a workstation on the robot's camera.

  python detect.py http://<robot>:81/snapshot.jpg --follow     prints head commands that keep the face centred
Only positions are computed; no image is stored and nobody is identified."""
import argparse, time, urllib.request
import cv2, numpy as np
FOV = (1.05, .80)                               # OV2640 field of view [rad], width and height
HSV = {"red": [((0, 120, 70), (9, 255, 255)), ((171, 120, 70), (180, 255, 255))], "green": [((40, 80, 50), (85, 255, 255))], "blue": [((95, 110, 50), (130, 255, 255))], "yellow": [((20, 110, 90), (34, 255, 255))]}
_f = cv2.CascadeClassifier(cv2.data.haarcascades + "haarcascade_frontalface_default.xml")


def faces(bgr):
    g = cv2.equalizeHist(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)); return [dict(zip("xywh", map(int, r))) for r in _f.detectMultiScale(g, 1.1, 7, minSize=(28, 28))]


def largest_blob(bgr, colour, min_area=120):
    h = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV); m = sum(cv2.inRange(h, np.array(a), np.array(b)) for a, b in HSV[colour]).astype(np.uint8); c, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE); c = max(c, key=cv2.contourArea, default=None)
    if c is None or cv2.contourArea(c) < min_area: return None
    k = cv2.moments(c); return dict(x=k["m10"]/k["m00"], y=k["m01"]/k["m00"], area=k["m00"])


def head_error(x, y, w, h): return (.5 - x/w)*FOV[0], (y/h - .5)*FOV[1]      # yaw left positive, pitch down positive


def main():
    a = argparse.ArgumentParser(); a.add_argument("url"); a.add_argument("--follow", action="store_true"); o = a.parse_args(); yaw = pitch = 0.
    while True:
        im = cv2.imdecode(np.frombuffer(urllib.request.urlopen(o.url, timeout=5).read(), np.uint8), cv2.IMREAD_COLOR); f = faces(im)
        if f: b = max(f, key=lambda q: q["w"]); ey, ep = head_error(b["x"] + b["w"]/2, b["y"] + b["h"]/2, im.shape[1], im.shape[0]); yaw = float(np.clip(yaw + .5*ey, -1.2, 1.2)); pitch = float(np.clip(pitch + .5*ep, -.4, .6)); print(f"face yaw={yaw:+.2f} pitch={pitch:+.2f}", flush=True)
        if not o.follow: break
        time.sleep(.2)


if __name__ == "__main__": main()
