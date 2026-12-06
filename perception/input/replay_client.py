from __future__ import annotations

import argparse
import asyncio
import json
import time
from dataclasses import dataclass
from typing import Iterable, Iterator

from perception.input.quest_message import Gesture, MESSAGE_TYPE, QuestMessage


@dataclass
class ReplayConfig:
    session_id: str = "replay-01"
    rate_hz: float = 30.0

    @property
    def period(self) -> float:
        return 1.0 / self.rate_hz


def script_to_messages(
    steps: Iterable[tuple[float, tuple[float, float], tuple[float, float], str]],
    config: ReplayConfig | None = None,
) -> Iterator[QuestMessage]:
    """Expand a compact script into a packet stream.

    Each step is ``(hold_seconds, gaze_uv, hand_uv, gesture)`` and is repeated at
    the configured rate, which is how the headset actually behaves: it streams
    the held pose every frame rather than sending one event. Replaying it this
    way is what exercises the adapter's rising-edge logic.
    """
    config = config or ReplayConfig()
    frame_id = 0
    now = 0.0
    for hold_seconds, gaze_uv, hand_uv, gesture in steps:
        frames = max(1, int(round(hold_seconds / config.period)))
        for _ in range(frames):
            yield QuestMessage(
                session_id=config.session_id,
                frame_id=frame_id,
                timestamp=now,
                gaze_uv=gaze_uv,
                hand_uv=hand_uv,
                gaze_valid=True,
                hand_valid=True,
                gesture=Gesture(gesture),
            )
            frame_id += 1
            now += config.period


def load_jsonl(path: str) -> Iterator[QuestMessage]:
    with open(path, "r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                yield QuestMessage.from_dict(json.loads(line))


def write_jsonl(path: str, messages: Iterable[QuestMessage]) -> int:
    count = 0
    with open(path, "w", encoding="utf-8") as handle:
        for message in messages:
            handle.write(message.to_json() + "\n")
            count += 1
    return count


async def send(
    messages: Iterable[QuestMessage],
    url: str = "ws://127.0.0.1:8766",
    realtime: bool = True,
    rate_hz: float = 30.0,
) -> int:
    import websockets

    sent = 0
    period = 1.0 / rate_hz
    async with websockets.connect(url) as connection:
        start = time.monotonic()
        for index, message in enumerate(messages):
            # Restamp on send so the receiver sees a live stream, not the
            # timestamps baked in when the script was written.
            live = QuestMessage(
                session_id=message.session_id,
                frame_id=message.frame_id,
                timestamp=time.monotonic(),
                gaze_uv=message.gaze_uv,
                hand_uv=message.hand_uv,
                gaze_valid=message.gaze_valid,
                hand_valid=message.hand_valid,
                gesture=message.gesture,
            )
            await connection.send(live.to_json())
            sent += 1
            if realtime:
                target = start + (index + 1) * period
                delay = target - time.monotonic()
                if delay > 0:
                    await asyncio.sleep(delay)
    return sent


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Replay headset packets without a Quest")
    parser.add_argument("--url", default="ws://127.0.0.1:8766")
    parser.add_argument("--jsonl", help="packet file to replay; omit to use the demo script")
    parser.add_argument("--dump", help="write the demo script to this JSONL file and exit")
    parser.add_argument("--rate", type=float, default=30.0)
    parser.add_argument("--fast", action="store_true", help="send as fast as possible")
    args = parser.parse_args(argv)

    if args.jsonl:
        messages = list(load_jsonl(args.jsonl))
    else:
        messages = list(script_to_messages(DEMO_SCRIPT))

    if args.dump:
        count = write_jsonl(args.dump, messages)
        print(f"wrote {count} packets to {args.dump}")
        return 0

    sent = asyncio.run(send(messages, args.url, not args.fast, args.rate))
    print(f"sent {sent} packets to {args.url}")
    return 0


# Gaze and hand agree on one point long enough to dwell, then EXECUTE fires once.
DEMO_SCRIPT = [
    (1.0, (0.30, 0.40), (0.31, 0.41), "NONE"),
    (1.0, (0.60, 0.55), (0.59, 0.56), "NONE"),
    (0.2, (0.60, 0.55), (0.59, 0.56), "EXECUTE"),
    (0.5, (0.60, 0.55), (0.59, 0.56), "NONE"),
]

if __name__ == "__main__":
    raise SystemExit(main())
