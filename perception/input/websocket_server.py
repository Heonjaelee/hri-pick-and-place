from __future__ import annotations

import asyncio
import contextlib
import json
import logging
import time
from dataclasses import dataclass
from typing import Callable

from perception.input.quest_adapter import AdapterResult, QuestAdapter
from perception.input.quest_message import (
    Gesture,
    MessageError,
    QuestMessage,
    from_legacy_dict,
    from_tracking_dict,
    is_legacy_payload,
    is_tracking_payload,
)

LOGGER = logging.getLogger(__name__)

DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = 8766          # QuestSender.cs already targets this port


@dataclass
class ServerStats:
    received: int = 0
    accepted: int = 0
    rejected: int = 0
    invalid: int = 0
    legacy: int = 0
    tracking: int = 0
    side: int = 0          # 입력 처리에 쓰지 않고 기록만 하는 패킷 (hand_joints)


# 앱이 입력과 별도로 보내는 기록용 패킷. 입력 처리기(adapter)로 넘기지 않는다.
# QuestSender.cs 가 type 을 맨 앞에 쓰므로 접두어로 가려낸다 (JSON 을 두 번 파싱하지 않는다).
SIDE_PREFIXES = ('{"type":"hand_joints"',)


class QuestInputServer:
    """Receives headset packets and hands accepted ones to a callback.

    Only one headset may drive the robot at a time. A second connection is
    refused rather than interleaved: two senders would produce a frame_id
    sequence that jumps back and forth, and the adapter would drop half of it
    as out-of-order while the operator wondered why selection stopped working.
    """

    def __init__(
        self,
        adapter: QuestAdapter,
        on_result: Callable[[AdapterResult, QuestMessage], None] | None = None,
        on_invalid: Callable[[object, MessageError], None] | None = None,
        tracking_gestures: dict[str, Gesture] | None = None,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.adapter = adapter
        self.on_result = on_result
        self.on_invalid = on_invalid
        self.tracking_gestures = tracking_gestures or {}
        self.host = host
        self.port = port
        self.clock = clock
        self.stats = ServerStats()
        # 받은 원본 메시지 전부 (입력·기록용 모두). 평가 기록에 쓴다.
        self.on_raw: Callable[[object], None] | None = None
        self._active: object | None = None
        self._server: object | None = None

    async def handler(self, connection) -> None:
        if self._active is not None:
            LOGGER.warning("Refusing a second headset connection")
            await connection.close(code=1013, reason="another session is active")
            return

        self._active = connection
        self.adapter.set_connected(True)
        LOGGER.info("Headset connected")
        import websockets
        try:
            async for raw in connection:
                self.stats.received += 1
                if self.on_raw is not None:
                    self.on_raw(raw)
                if isinstance(raw, str) and raw.startswith(SIDE_PREFIXES):
                    self.stats.side += 1
                    continue
                try:
                    message = self._parse(raw)
                except MessageError as exc:
                    self.stats.invalid += 1
                    LOGGER.debug("Dropped packet: %s", exc)
                    if self.on_invalid is not None:
                        self.on_invalid(raw, exc)
                    continue

                result = self.adapter.process(message, self.clock())
                if result.accepted:
                    self.stats.accepted += 1
                else:
                    self.stats.rejected += 1
                if self.on_result is not None:
                    self.on_result(result, message)
        except websockets.ConnectionClosed:
            # 헤드셋 앱이 강제 종료되면 close frame 없이 끊긴다. 정상적인 종료로 본다.
            pass
        finally:
            self._active = None
            # Blocks new execute requests until the headset is back.
            self.adapter.set_connected(False)
            LOGGER.info("Headset disconnected: %s", self.stats)

    def _parse(self, raw) -> QuestMessage:
        try:
            payload = json.loads(raw)
        except (json.JSONDecodeError, TypeError) as exc:
            raise MessageError(f"invalid JSON: {exc}") from exc
        if is_tracking_payload(payload):
            if self.stats.tracking == 0:
                LOGGER.warning("Headset 'tracking' packet format detected (head + hand pointer)")
            self.stats.tracking += 1
            return from_tracking_dict(payload, self.tracking_gestures)
        if is_legacy_payload(payload):
            # 옛 앱은 frame 번호와 시각을 보내지 않으므로 여기서 채운다.
            if self.stats.legacy == 0:
                LOGGER.warning("Legacy headset packet format detected "
                               "(gaze only, no hand position)")
            self.stats.legacy += 1
            return from_legacy_dict(payload, frame_id=self.stats.legacy,
                                    timestamp=self.clock(), session_id="legacy")
        return QuestMessage.from_dict(payload)

    async def serve_forever(self) -> None:
        import websockets

        async with websockets.serve(self.handler, self.host, self.port) as server:
            self._server = server
            LOGGER.info("Listening on ws://%s:%d", self.host, self.port)
            await asyncio.Future()


def main(argv: list[str] | None = None) -> int:
    import argparse

    from perception.input.quest_adapter import AdapterConfig

    parser = argparse.ArgumentParser(description="Quest input WebSocket server")
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args(argv)

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
    )

    adapter = QuestAdapter(AdapterConfig(args.width, args.height))

    def report(result: AdapterResult, message: QuestMessage) -> None:
        if result.command is not None:
            LOGGER.info("frame %d -> %s", message.frame_id, result.command.value)
        elif not result.accepted:
            LOGGER.debug("frame %d rejected: %s", message.frame_id, result.reject_reason)

    server = QuestInputServer(adapter, report, args.host, args.port)
    with contextlib.suppress(KeyboardInterrupt):
        asyncio.run(server.serve_forever())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
