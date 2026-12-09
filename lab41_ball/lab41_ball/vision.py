import cv2
import numpy as np

RANGES = {
    'pink': [((145, 80, 70), (179, 255, 255))],
    'blue': [((95, 140, 70), (130, 255, 255))],
    'ghost': [((50, 10, 130), (72, 70, 255))],
}


def find_ball(bgr, color='pink', min_radius=4, width=320):
    h, w = bgr.shape[:2]
    scale = width / float(w)
    small = cv2.resize(bgr, (width, int(h * scale)))
    hsv = cv2.cvtColor(cv2.GaussianBlur(small, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in RANGES[color]:
        mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in contours:
        (x, y), r = cv2.minEnclosingCircle(c)
        if r < min_radius:
            continue
        fill = cv2.contourArea(c) / (np.pi * r * r)
        if fill < 0.45:
            continue
        if best is None or r > best[2]:
            best = (x, y, r)
    if best is None:
        return None, small, mask
    x, y, r = best
    return ((x - width / 2.0) / (width / 2.0), r, y / small.shape[0]), small, mask
