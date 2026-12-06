#!/usr/bin/env python3
"""
Quest에서 오는 packet을 실시간으로 보여준다. Unity 쪽 배선 확인용.

  python3 tools/quest_monitor.py --width 1280 --height 720

Quest의 QuestSender.pcAddress 를 ws://<이 PC의 IP>:8766 으로 맞출 것.
"""
from __future__ import annotations

import argparse
import asyncio
import pathlib
import socket
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from perception.input.quest_adapter import AdapterConfig, QuestAdapter
from perception.input.quest_message import parse_gesture_map
from perception.input.websocket_server import QuestInputServer


def local_ips() -> list[str]:
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


async def main() -> int:
    import logging
    logging.basicConfig(level=logging.WARNING, format="  [%(levelname)s] %(message)s")
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--show-invalid", type=int, default=5, help="형식이 맞지 않는 패킷 원문을 몇 개 보여줄지")
    ap.add_argument("--record", default="", help="받은 패킷 원문을 이 파일에 기록한다")
    ap.add_argument("--gestures", default="",
                    help="tracking 형식 앱의 손 모양 → 명령. 예: 'Rock=EXECUTE,Scissors=CANCEL' (기본: 연결 안 함)")
    args = ap.parse_args()

    adapter = QuestAdapter(AdapterConfig(args.width, args.height))
    state = {"last_print": 0.0, "commands": [], "rate_t": time.monotonic(), "rate_n": 0, "hz": 0.0}

    def on_result(result, message):
        if rec is not None:
            import json as _json
            rec.write(_json.dumps({"frame": message.frame_id, "t": message.timestamp,
                                   "gaze": message.gaze_uv, "hand": message.hand_uv,
                                   "gaze_valid": message.gaze_valid, "hand_valid": message.hand_valid,
                                   **(message.extras or {})}) + "\n")
            rec.flush()
        state["rate_n"] += 1
        now = time.monotonic()
        if now - state["rate_t"] >= 1.0:
            state["hz"] = state["rate_n"] / (now - state["rate_t"])
            state["rate_t"], state["rate_n"] = now, 0

        if result.command is not None:
            state["commands"].append(result.command.value)
            print(f"\n  ★ {result.command.value}  (frame {message.frame_id})")

        if now - state["last_print"] < 0.1:
            return
        state["last_print"] = now

        if not result.accepted:
            sys.stdout.write(f"\r  거부: {result.reject_reason.value:16s}"
                             + " " * 40)
            sys.stdout.flush()
            return

        g = f"({result.gaze_xy[0]:6.1f},{result.gaze_xy[1]:6.1f})" if result.gaze_xy else "   무효      "
        h = f"({result.hand_xy[0]:6.1f},{result.hand_xy[1]:6.1f})" if result.hand_xy else "   무효      "
        d = f"{result.delay_seconds*1000:5.1f}ms" if result.delay_seconds is not None else "  -  "
        agree = ""
        if result.gaze_xy and result.hand_xy:
            dist = ((result.gaze_xy[0]-result.hand_xy[0])**2
                    + (result.gaze_xy[1]-result.hand_xy[1])**2) ** 0.5
            agree = f"  일치도 {dist:5.1f}px"
        ex = message.extras or {}
        app = ""
        if ex:
            act = "+".join(ex.get("active") or []) or "-"
            app = (f"  | 앱:{ex.get('state')} dwell {float(ex.get('dwell') or 0):.2f}"
                   f" 일치{'O' if ex.get('aligned') else 'X'} sel {ex.get('selection_id')} 손모양 {act}")
        sys.stdout.write(f"\r  f{message.frame_id:6d} {state['hz']:4.1f}Hz  "
                         f"gaze{g}  hand{h}  지연{d}  {message.gesture.value:8s}{agree}{app}    ")
        sys.stdout.flush()

    rec = open(args.record, "w", encoding="utf-8") if args.record else None
    if rec:
        print(f"패킷 기록: {args.record}")

    shown = {"n": 0}
    dump_path = ROOT / "data/quest_packets_raw.jsonl"
    dump = open(dump_path, "w", encoding="utf-8")
    dumped = {"n": 0}
    print(f"형식 불일치 패킷 원문 저장: {dump_path} (최대 3000개)")

    def on_invalid(raw, exc):
        if dumped["n"] < 3000:
            dump.write((raw if isinstance(raw, str) else raw.decode("utf-8", "replace")) + "\n")
            dump.flush()
            dumped["n"] += 1
        if shown["n"] < args.show_invalid:
            shown["n"] += 1
            text = raw if isinstance(raw, str) else repr(raw[:200])
            print(f"\n  ✗ 형식 불일치 ({exc}):\n    {text[:300]}", flush=True)

    server = QuestInputServer(adapter, on_result, on_invalid, parse_gesture_map(args.gestures),
                              args.host, args.port)

    print(f"영상 기준 해상도: {args.width}x{args.height}")
    print(f"수신 대기: ws://{args.host}:{args.port}")
    ips = local_ips()
    if ips:
        print("\nQuest의 QuestSender.pcAddress 에 넣을 주소:")
        for ip in ips:
            print(f"    ws://{ip}:{args.port}")
    print("\nCtrl+C 로 종료\n")

    import websockets
    try:
        async with websockets.serve(server.handler, args.host, args.port):
            await asyncio.Future()
    except KeyboardInterrupt:
        pass
    finally:
        print(f"\n\n수신 {server.stats.received}  채택 {server.stats.accepted}  "
              f"거부 {server.stats.rejected}  무효 {server.stats.invalid}")
        if state["commands"]:
            print(f"받은 명령: {state['commands']}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except KeyboardInterrupt:
        pass
