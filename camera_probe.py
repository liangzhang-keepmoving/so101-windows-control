"""Probe available cameras and save one frame per camera for inspection."""
import sys
from pathlib import Path
import cv2

OUT = Path(__file__).resolve().parent / "camera_frames"
OUT.mkdir(parents=True, exist_ok=True)

max_index = int(sys.argv[1]) if len(sys.argv) > 1 else 6
for idx in range(max_index):
    cap = cv2.VideoCapture(idx)
    if not cap.isOpened():
        print(f"camera {idx}: FAILED")
        cap.release()
        continue
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    cc = "".join(chr((fourcc >> 8 * i) & 0xFF) for i in range(4))
    ok, frame = cap.read()
    if ok:
        path = OUT / f"cam_{idx}.png"
        cv2.imwrite(str(path), frame)
        print(f"camera {idx}: {w}x{h} @ {fps:.1f}fps fourcc={cc} -> {path} ({frame.shape})")
    else:
        print(f"camera {idx}: {w}x{h} @ {fps:.1f}fps fourcc={cc} but read FAILED")
    cap.release()
