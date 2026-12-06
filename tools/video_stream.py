#!/usr/bin/env python3
"""
oCamS 좌영상을 JPEG로 Quest(VideoReceiver.cs)에 전송한다. 기본 포트 8765.

ROS를 쓰지 않는다. hri_camera/camera_node.py 는 이 카메라의 프레임 포맷을
잘못 다루고(좌우가 가로로 이어붙어 있다고 가정), 이 연구에 필요 없는
스테레오 깊이까지 계산한다. tools/ocams.py 의 검증된 캡처를 직접 쓴다.

★ 화면 전체를 보내고 스케일만 줄인다. 절대 크롭하지 않는다.
  Quest는 보이는 영상 기준으로 UV(0~1)를 만들고 PC는 그 UV에
  카메라 해상도를 곱해 픽셀로 되돌린다. 크롭하면 그 대응이 깨진다.
"""
from __future__ import annotations

import argparse
import asyncio
import pathlib
import sys
import threading
import time

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import ocams


class CameraSource:
    """카메라를 한 번만 열고 최신 JPEG 한 장을 계속 갱신한다."""

    def __init__(self, device: str, scale: float, quality: int, fps: float,
                 gamma: float | None, undistorter=None, live="auto") -> None:
        self.undistorter = undistorter
        # 평가 실험 (2026-11-10): 진행 화면이 요청하면 전체 해상도 사진을 저장하고, 시도 중에는
        # 출발 물체·도착 칸을 영상에 그린다 (뷰어와 같은 코드 — experiment/live.py). 실험이 아니면 아무것도 안 한다.
        if live == "auto":
            try:
                sys.path.insert(0, str(ROOT))
                from experiment.live import Live
                live = Live("camera_source")
            except Exception as exc:          # noqa: BLE001 — 실험 모듈이 없어도 영상은 나가야 한다
                print(f"실험 표시 끔: {exc}", file=sys.stderr)
                live = None
        self.live = live
        self.device = device
        self.scale = scale
        self.quality = quality
        self.period = 1.0 / fps
        self.lut = None
        if gamma:
            self.lut = np.array(
                [((i / 255.0) ** gamma) * 255 for i in range(256)]
            ).astype(np.uint8)

        self.latest: bytes | None = None
        self.frame_size: tuple[int, int] | None = None
        self.frames = 0
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.gains: np.ndarray | None = None

    def start(self) -> None:
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self) -> None:
        cap = ocams.open_camera(self.device)
        try:
            while not self.stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    time.sleep(0.005)
                    continue
                try:
                    left_bayer, _ = ocams.separate_stereo(frame)
                except RuntimeError as exc:
                    print(f"\n프레임 포맷 오류: {exc}", file=sys.stderr)
                    break

                image = ocams.to_bgr(left_bayer)
                if self.gains is None:
                    self.gains = ocams.gray_world_gains(image)
                image = ocams.apply_gains(image, self.gains)
                if self.undistorter is not None:
                    image = self.undistorter(image)
                if self.lut is not None:
                    image = cv2.LUT(image, self.lut)
                if self.live is not None:
                    self.live.handle_snapshot(image)
                    image = self.live.draw(image)

                if self.scale != 1.0:
                    image = cv2.resize(image, None, fx=self.scale, fy=self.scale,
                                       interpolation=cv2.INTER_AREA)

                ok, encoded = cv2.imencode(
                    ".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, self.quality]
                )
                if ok:
                    with self.lock:
                        self.latest = encoded.tobytes()
                        self.frame_size = (image.shape[1], image.shape[0])
                        self.frames += 1
                time.sleep(self.period)
        finally:
            cap.release()

    def read(self) -> bytes | None:
        with self.lock:
            return self.latest


async def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="/dev/video0")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--quality", type=int, default=75, help="JPEG 품질 1-100")
    ap.add_argument("--scale", type=float, default=1.0, help="전송 해상도 배율")
    ap.add_argument("--no-undistort", action="store_true")
    ap.add_argument("--gamma", type=float, default=0.55,
                    help="밝기 보정. 1.0=보정 없음. 현재 장면이 어두워 기본 0.55")
    args = ap.parse_args()

    from undistort import Undistorter
    und = None if args.no_undistort else Undistorter.from_config()
    print("왜곡 보정:", "켬" if und is not None else "끔")
    source = CameraSource(args.device, args.scale, args.quality, args.fps, args.gamma, und)
    source.start()

    for _ in range(100):
        if source.read() is not None:
            break
        await asyncio.sleep(0.05)

    if source.read() is None:
        print("카메라에서 프레임을 받지 못했다. 다른 프로그램이 점유 중인지 확인할 것.",
              file=sys.stderr)
        return 1

    w, h = source.frame_size
    print(f"카메라 {args.device} → 전송 {w}x{h}  JPEG q{args.quality}  {args.fps:.0f}fps")
    print(f"프레임당 {len(source.read())/1024:.0f} KB  "
          f"≈ {len(source.read())*args.fps/125000:.1f} Mbps")
    print(f"수신 대기: ws://{args.host}:{args.port}")
    print("\nQuest의 VideoReceiver.pcAddress = ws://10.8.143.41:8765")
    print("Ctrl+C 로 종료\n")

    clients: set = set()

    async def handler(connection):
        clients.add(connection)
        peer = getattr(connection, "remote_address", ("?",))[0]
        print(f"\n  ▶ 연결됨: {peer}  (총 {len(clients)})")
        sent = 0
        try:
            while True:
                data = source.read()
                if data:
                    await connection.send(data)
                    sent += 1
                    if sent % 30 == 0:
                        sys.stdout.write(f"\r  전송 {sent} 프레임  "
                                         f"캡처 {source.frames}  ")
                        sys.stdout.flush()
                await asyncio.sleep(1.0 / args.fps)
        except Exception:
            pass
        finally:
            clients.discard(connection)
            print(f"\n  ◀ 연결 끊김: {peer}  (전송 {sent} 프레임)")

    import websockets
    async with websockets.serve(handler, args.host, args.port, max_size=2 ** 22):
        try:
            while True:
                await asyncio.sleep(1.0)
        except (KeyboardInterrupt, asyncio.CancelledError):
            pass
        finally:
            source.stop.set()
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except KeyboardInterrupt:
        print()
