"""
최신 영상 한 장을 JPEG로 인코딩해 WebSocket 클라이언트(Quest VideoReceiver.cs)에 보낸다.

VideoReceiver.cs 는 바이너리 메시지 하나 = JPEG 한 장으로 받아
Texture2D.LoadImage 로 그린다. video_stream.py 와 같은 형식이다.

★ 반드시 카메라 전체 프레임을 보낸다. 자르면 안 된다 (줄이는 것은 괜찮다).
  Quest가 화면 기준 UV(0~1)를 만들고 PC가 그 UV에 원본 해상도를 곱해 픽셀로 되돌린다.

max_bytes — 현재 Hri_Quest 앱 호환용.
  앱이 쓰는 Meta.Net.NativeWebSocket 은 8192 바이트 버퍼로 받으면서 조각마다
  OnMessage 를 부르고, VideoReceiver.cs 는 마지막 조각만 남긴다.
  JPEG 한 장이 8KB를 넘으면 깨진 조각만 디코딩하려다 실패해 화면이 검게 남는다.
  그래서 한 장이 max_bytes 이하가 되도록 화질(필요하면 해상도)을 자동으로 낮춘다.
"""
from __future__ import annotations

import asyncio
import threading
import time

import cv2
import numpy as np


class JpegBroadcaster:
    def __init__(self, host: str = "0.0.0.0", port: int = 8765,
                 fps: float = 30.0, quality: int = 75,
                 max_width: int = 0, max_bytes: int = 0) -> None:
        self.host, self.port = host, port
        self.period = 1.0 / fps
        self.quality = quality
        self._latest: bytes | None = None
        self._clients = 0
        self._sent = 0
        self._peers: list[str] = []
        self.error: str | None = None
        self._ready = threading.Event()
        self.max_width = max_width
        self.max_bytes = max_bytes
        self.last_bytes = 0
        self.last_quality = quality
        self.last_width = 0
        self.oversize = 0          # max_bytes 를 끝내 못 맞춘 프레임 수 (보내지 않음)

    # -- 공개 API -----------------------------------------------------------
    @property
    def clients(self) -> int:
        return self._clients

    @property
    def peers(self) -> list[str]:
        return list(self._peers)

    @property
    def sent(self) -> int:
        return self._sent

    def start(self) -> bool:
        threading.Thread(target=self._run, daemon=True).start()
        self._ready.wait(timeout=3.0)
        return self.error is None

    def output_scale(self, width: int) -> float:
        """원본 폭 대비 실제 송신 배율 (오버레이 선 두께 조정용)."""
        if self.max_width and width > self.max_width:
            return self.max_width / width
        return 1.0

    def publish(self, image_bgr: np.ndarray) -> None:
        """보는 사람이 없으면 인코딩도 하지 않는다."""
        if self._clients == 0:
            return
        img = image_bgr
        if self.max_width and img.shape[1] > self.max_width:
            h = round(img.shape[0] * self.max_width / img.shape[1])
            img = cv2.resize(img, (self.max_width, h), interpolation=cv2.INTER_AREA)

        opt = [cv2.IMWRITE_JPEG_OPTIMIZE, 1]      # 허프만 최적화: 같은 화질에서 10~25% 작아진다
        if not self.max_bytes:
            ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality] + opt)
            if ok:
                self._store(enc, self.quality, img.shape[1])
            return

        # 직전 화질 근처에서 시작해 한도 안에 들어올 때까지 낮춘다.
        # 화질을 25 밑으로 뭉개느니 해상도를 줄이는 편이 보기 낫다.
        for step in range(4):                      # 해상도 축소는 최대 세 번
            q = min(self.quality, self.last_quality + 5)
            floor = 25 if step < 3 else 10
            while q >= floor:
                ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q] + opt)
                if ok and len(enc) <= self.max_bytes:
                    self._store(enc, q, img.shape[1])
                    return
                q -= 5
            img = cv2.resize(img, (img.shape[1] * 3 // 4, img.shape[0] * 3 // 4),
                             interpolation=cv2.INTER_AREA)
        self.oversize += 1                         # 깨진 화면보다 직전 화면 유지가 낫다

    def _store(self, enc: np.ndarray, quality: int, width: int) -> None:
        self._latest = enc.tobytes()
        self.last_bytes = len(self._latest)
        self.last_quality = quality
        self.last_width = width

    # -- 내부 ---------------------------------------------------------------
    def _run(self) -> None:
        try:
            asyncio.run(self._serve())
        except Exception as exc:   # 포트 사용 중 등
            self.error = f"{type(exc).__name__}: {exc}"
            self._ready.set()

    async def _serve(self) -> None:
        import websockets
        async with websockets.serve(self._handler, self.host, self.port, max_size=2 ** 22):
            self._ready.set()
            await asyncio.Future()

    async def _handler(self, connection) -> None:
        peer = str(getattr(connection, "remote_address", ("?",))[0])
        self._clients += 1
        self._peers.append(peer)
        print(f"[quest-video] 연결됨: {peer} (총 {self._clients})", flush=True)
        last_sent = None
        try:
            while True:
                data = self._latest
                if data is not None and data is not last_sent:
                    await connection.send(data)
                    last_sent = data
                    self._sent += 1
                await asyncio.sleep(self.period)
        except Exception:
            pass
        finally:
            self._clients -= 1
            if peer in self._peers:
                self._peers.remove(peer)
            print(f"[quest-video] 연결 끊김: {peer} (총 {self._clients})", flush=True)
