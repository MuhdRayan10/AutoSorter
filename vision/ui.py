"""Small OpenCV desktop tools for Mac calibration and bounding-box labelling."""
from __future__ import annotations

import numpy as np


def preview(image):
    import cv2

    scale = min(1.0, 1200 / image.shape[1], 760 / image.shape[0])
    return cv2.resize(image, None, fx=scale, fy=scale), scale


def click_points(image, count: int, title="Click reference marks"):
    import cv2

    shown, scale = preview(image)
    points = []

    def mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONUP and len(points) < count:
            points.append((x / scale, y / scale))

    cv2.namedWindow(title)
    cv2.setMouseCallback(title, mouse)
    print(f"{title}: click {count} points in order. Enter accepts, Backspace undoes, Esc cancels.")
    try:
        while True:
            canvas = shown.copy()
            for i, p in enumerate(points):
                pixel = tuple(int(v * scale) for v in p)
                cv2.circle(canvas, pixel, 4, (0, 220, 0), -1)
                cv2.putText(canvas, str(i + 1), pixel, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            cv2.putText(canvas, f"{len(points)}/{count}  Enter: accept  Backspace: undo  Esc: cancel",
                        (8, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 180, 255), 1)
            cv2.imshow(title, canvas)
            key = cv2.waitKey(20) & 0xFF
            if key == 27 or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                raise KeyboardInterrupt
            if key in (8, 127) and points:
                points.pop()
            if key in (10, 13) and len(points) == count:
                return np.asarray(points, dtype=float)
    finally:
        cv2.destroyWindow(title)


def select_boxes(image, title="Draw component boxes"):
    import cv2

    shown, scale = preview(image)
    print("Draw each component's full box (including leads). Enter/Space adds it; Esc finishes.")
    try:
        rects = cv2.selectROIs(title, shown, showCrosshair=True, fromCenter=False)
    finally:
        cv2.destroyAllWindows()
    return [(float(x / scale), float(y / scale), float((x + w) / scale), float((y + h) / scale))
            for x, y, w, h in rects if w > 1 and h > 1]
