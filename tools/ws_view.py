#!/usr/bin/env python3
"""보기 전용 창 (2026-11-17). 서버가 헤드셋에 보내는 영상(WebSocket, 메시지 하나 = JPEG 한 장)을 PC 에서도 받아 본다.

텔레옵 서버가 카메라를 잡고 있으면 뷰어(stream_view)를 같이 띄울 수 없어 실험자가 볼 화면이 없었다.
JpegBroadcaster 는 연결마다 최신 프레임을 보내므로 헤드셋 연결에는 영향이 없다 (서버 보고줄 연결 수만 1 늘어난다).

    python tools/ws_view.py            # q 로 끝
"""
from __future__ import annotations

import argparse
import asyncio

import cv2
import numpy as np


async def run(url: str, scale: float) -> None:
    import websockets
    async with websockets.connect(url, max_size=2 ** 22) as ws:
        print(f"연결: {url}  (창에서 q 로 끝)")
        while True:
            data = await ws.recv()
            if not isinstance(data, bytes):
                continue
            img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            if scale != 1.0:
                img = cv2.resize(img, None, fx=scale, fy=scale)
            cv2.imshow("ws_view", img)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    cv2.destroyAllWindows()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="ws://127.0.0.1:8765")
    ap.add_argument("--scale", type=float, default=2.0, help="창 확대 배율 (서버는 640x360 으로 보낸다)")
    a = ap.parse_args()
    try:
        asyncio.run(run(a.url, a.scale))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
