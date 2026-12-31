#!/usr/bin/env python3
"""Locate a white paper sheet in a camera frame (OpenCV).

Usage:
  python vision.py --camera 1 --save            # capture one frame and detect
  python vision.py --camera 1 --preview 10      # collect 10 frames over 5 s
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE / "camera_frames"


def detect_paper(frame: np.ndarray) -> dict | None:
    """Find a bright, low-saturation quadrilateral (paper sheet)."""
    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # bright & low saturation -> white / off-white paper
    mask = cv2.inRange(hsv, np.array([0, 0, 140]), np.array([180, 95, 255]))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_score = 0.0
    for cnt in contours:
        area = cv2.contourArea(cnt)
        ratio = area / (w * h)
        if not (0.015 <= ratio <= 0.45):
            continue  # ignore tiny noise and whole-background regions (e.g. ceiling)
        peri = cv2.arcLength(cnt, True)
        approx = cv2.approxPolyDP(cnt, 0.03 * peri, True)
        if len(approx) != 4 or not cv2.isContourConvex(approx):
            continue
        x, y, bw, bh = cv2.boundingRect(approx)
        # a sheet lying on a desk should not touch all image borders
        if x <= 2 and y <= 2 and x + bw >= w - 2 and y + bh >= h - 2:
            continue
        aspect = bw / max(bh, 1)
        if not (0.3 < aspect < 3.3):
            continue
        # prefer large, near-white, rectangular regions
        score = ratio
        if score > best_score:
            best_score = score
            M = cv2.moments(cnt)
            cx = int(M["m10"] / M["m00"]) if M["m00"] else x + bw // 2
            cy = int(M["m01"] / M["m00"]) if M["m00"] else y + bh // 2
            best = {
                "center_px": [cx, cy],
                "center_norm": [round(cx / w, 3), round(cy / h, 3)],
                "bbox": [x, y, bw, bh],
                "corners_px": [[int(p[0][0]), int(p[0][1])] for p in approx],
                "area_ratio": round(area / (w * h), 4),
            }
    return best


def main():
    p = argparse.ArgumentParser(description="摄像头纸张检测")
    p.add_argument("--camera", type=int, default=1)
    p.add_argument("--preview", type=int, default=1, help="采集帧数")
    p.add_argument("--interval", type=float, default=0.4, help="采集间隔（秒）")
    args = p.parse_args()

    OUT.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise RuntimeError(f"无法打开摄像头 {args.camera}")

    results = []
    for i in range(args.preview):
        ok, frame = cap.read()
        if not ok:
            print(f"frame {i}: read failed")
            continue
        det = detect_paper(frame)
        annotated = frame.copy()
        if det:
            pts = np.array(det["corners_px"], np.int32)
            cv2.polylines(annotated, [pts], True, (0, 255, 0), 2)
            cv2.circle(annotated, tuple(det["center_px"]), 6, (0, 0, 255), -1)
        img_path = OUT / f"cam{args.camera}_det_{i}.png"
        cv2.imwrite(str(img_path), annotated)
        results.append({"frame": i, "image": str(img_path), "paper": det})
        print(f"frame {i}: paper={det['center_px'] if det else None} area={det['area_ratio'] if det else 0} -> {img_path}")
        if i + 1 < args.preview:
            time.sleep(args.interval)
    cap.release()
    (OUT / f"cam{args.camera}_detect.json").write_text(
        json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8"
    )


if __name__ == "__main__":
    main()
