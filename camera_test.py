"""Phone / USB camera test for the robot-vision project.

Examples
--------
python camera_test.py --list
python camera_test.py --source 0
python camera_test.py --source http://192.168.1.23:8080/video
python camera_test.py --source http://127.0.0.1:8080/video
python camera_test.py --source rtsp://192.168.1.23:8554/live

Keys
----
s : save a snapshot to snapshots/
q / Esc : quit
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2

from camera_config import CAMERA_SOURCE


class LatestFrameCamera:
    """Keep only the newest frame so a slow network stream cannot build a backlog."""

    def __init__(self, source: int | str, width: int, height: int) -> None:
        self.source = source
        self.cap = _open_capture(source)
        if not self.cap.isOpened():
            raise RuntimeError(
                f"Cannot open camera source: {source!r}\n"
                "Check the URL / index, make sure the phone server is running, "
                "and confirm the PC and phone are on the same network."
            )

        # Best effort: these properties are not supported by every backend.
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if width > 0:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        if height > 0:
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

        self._frame = None
        self._seq = 0
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self) -> None:
        while self._running:
            ok, frame = self.cap.read()
            if not ok or frame is None:
                time.sleep(0.02)
                continue
            with self._lock:
                self._frame = frame
                self._seq += 1

    def read_latest(self):
        with self._lock:
            if self._frame is None:
                return None, self._seq
            return self._frame.copy(), self._seq

    def release(self) -> None:
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()


def _open_capture(source: int | str) -> cv2.VideoCapture:
    """Try sensible backends, then fall back to OpenCV's default."""
    if isinstance(source, int):
        backends = [cv2.CAP_DSHOW, cv2.CAP_MSMF, cv2.CAP_ANY]
    else:
        backends = [cv2.CAP_FFMPEG, cv2.CAP_ANY]

    for backend in backends:
        cap = cv2.VideoCapture(source, backend)
        if cap.isOpened():
            return cap
        cap.release()

    return cv2.VideoCapture(source)


def list_cameras(max_index: int = 6) -> None:
    print("Probing local camera indexes 0..%d ..." % (max_index - 1))
    found = 0
    for index in range(max_index):
        frame = None
        for backend in (cv2.CAP_DSHOW, cv2.CAP_MSMF):
            cap = cv2.VideoCapture(index, backend)
            if cap.isOpened():
                ok, candidate = cap.read()
                if ok and candidate is not None:
                    frame = candidate
                    cap.release()
                    break
            cap.release()
        if frame is None:
            continue
        h, w = frame.shape[:2]
        print(f"  [{index}] {w}x{h}")
        found += 1

    if not found:
        print("  No local camera found.")
    print("\nFor a phone stream, use its URL instead, e.g.:")
    print("  python camera_test.py --source http://192.168.1.23:8080/video")


def parse_source(value: str) -> int | str:
    value = value.strip()
    if value.isdigit():
        return int(value)
    return value


def main() -> int:
    parser = argparse.ArgumentParser(description="Phone/USB camera viewer for OpenCV")
    parser.add_argument(
        "--source",
        default=CAMERA_SOURCE,
        help="Camera index (0, 1, ...) or MJPEG/RTSP URL",
    )
    parser.add_argument("--width", type=int, default=1280, help="Requested width")
    parser.add_argument("--height", type=int, default=720, help="Requested height")
    parser.add_argument("--list", action="store_true", help="List local camera indexes")
    args = parser.parse_args()

    if args.list:
        list_cameras()
        return 0

    source = parse_source(args.source)
    print(f"Opening: {source!r}")
    try:
        camera = LatestFrameCamera(source, args.width, args.height)
    except RuntimeError as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        return 1

    snapshot_dir = Path(__file__).resolve().parent / "snapshots"
    last_seq = -1
    fps = 0.0
    fps_t0 = time.time()
    fps_frames = 0
    last_save: Path | None = None

    print("Press 's' to save a snapshot, 'q' or Esc to quit.")
    try:
        while True:
            frame, seq = camera.read_latest()
            if frame is None:
                if cv2.waitKey(50) & 0xFF in (ord("q"), 27):
                    break
                continue

            now = time.time()
            fps_frames += 1
            if now - fps_t0 >= 0.5:
                fps = fps_frames / (now - fps_t0)
                fps_frames = 0
                fps_t0 = now

            if seq != last_seq:
                last_seq = seq
                h, w = frame.shape[:2]
                cv2.putText(
                    frame,
                    f"{w}x{h}  FPS {fps:4.1f}  frame {seq}",
                    (12, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.75,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("robot-vision camera test", frame)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("s"):
                snapshot_dir.mkdir(exist_ok=True)
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                last_save = snapshot_dir / f"frame_{stamp}.jpg"
                cv2.imwrite(str(last_save), frame)
                print(f"Saved: {last_save.resolve()}")
    finally:
        camera.release()
        cv2.destroyAllWindows()

    if last_save is not None:
        print(f"Last snapshot: {last_save.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
