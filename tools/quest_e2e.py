#!/usr/bin/env python3
"""
End-to-end: replay_client → WebSocket → QuestAdapter → Supervisor → Mock Robot.

Quest 없이 전체 정상 경로가 COMPLETE 에 도달하는지 확인한다.
계획서 트랙 B의 W3 완료 기준.
"""
from __future__ import annotations

import asyncio
import pathlib
import sys
import time

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from perception.input.quest_adapter import AdapterConfig, QuestAdapter, SupervisorBridge
from perception.input.quest_message import Gesture
from perception.input.replay_client import ReplayConfig, script_to_messages, send
from perception.input.websocket_server import QuestInputServer
from perception.interaction.targeting import build_scene_objects
from perception.pipeline.board_geometry import grid_polygons
from perception.supervisor import MockScene, SupervisorConfig, SupervisorFSM, SupervisorState

IMAGE_W, IMAGE_H = 640, 560
PORT = 8799


def build_supervisor():
    corners = np.float32([[80, 40], [560, 40], [560, 520], [80, 520]])
    grid = grid_polygons(corners)
    physical, squares = build_scene_objects([grid["b2"], grid["f6"]], corners, [0.95, 0.90])
    supervisor = SupervisorFSM(
        MockScene(physical, squares),
        config=SupervisorConfig(dwell_seconds=0.6, arm_clear_seconds=0.3,
                                verification_required_frames=2, verification_max_frames=3),
    )
    return supervisor, squares


def to_uv(xy):
    return (xy[0] / IMAGE_W, xy[1] / IMAGE_H)


async def main() -> int:
    supervisor, squares = build_supervisor()
    source_uv = to_uv(squares["b2"].image_center)
    dest_uv = to_uv(squares["c3"].image_center)
    print(f"source b2 uv={source_uv[0]:.3f},{source_uv[1]:.3f}   "
          f"dest c3 uv={dest_uv[0]:.3f},{dest_uv[1]:.3f}")

    adapter = QuestAdapter(AdapterConfig(IMAGE_W, IMAGE_H))
    bridge = SupervisorBridge(supervisor)
    seen: list[str] = []
    reject: dict[str, int] = {}

    def on_result(result, message):
        if not result.accepted:
            key = result.reject_reason.value
            reject[key] = reject.get(key, 0) + 1
            return
        status = bridge.apply(result, time.monotonic())
        label = f"{status.state.value}/{status.interaction_state.value}"
        if not seen or seen[-1] != label:
            seen.append(label)
            print(f"  frame {message.frame_id:4d}  {label}"
                  + (f"   <{result.command.value}>" if result.command else ""))

    server = QuestInputServer(adapter, on_result, host="127.0.0.1", port=PORT)

    import websockets
    async with websockets.serve(server.handler, "127.0.0.1", PORT):
        script = [
            (1.0, source_uv, source_uv, "NONE"),     # 출발 물체 dwell
            (1.0, dest_uv,   dest_uv,   "NONE"),     # 목적지 dwell
            (0.2, dest_uv,   dest_uv,   "EXECUTE"),  # 실행
            (6.5, dest_uv,   dest_uv,   "NONE"),     # 로봇 동작 + 검증 동안 계속 스트리밍
        ]
        messages = list(script_to_messages(script, ReplayConfig(session_id="e2e-01")))
        print(f"replay {len(messages)} packets @30Hz ...\n")
        sent = await send(messages, f"ws://127.0.0.1:{PORT}", realtime=True, rate_hz=30.0)
        await asyncio.sleep(0.3)

    final = supervisor.status(time.monotonic())
    print(f"\n보낸 packet {sent}   수신 {server.stats.received}   "
          f"채택 {server.stats.accepted}   거부 {server.stats.rejected}   무효 {server.stats.invalid}")
    if reject:
        print(f"거부 사유: {reject}")
    print(f"상태 전이: {' → '.join(seen)}")
    print(f"\n최종 상태: {final.state.value}   command_id={final.command_id}")
    print(f"검증: {final.verification_consecutive}/{final.verification_samples}   error={final.error}")

    ok = final.state == SupervisorState.COMPLETE and final.error is None
    print("\n" + ("✅ PASS — Quest 없이 전체 정상 경로가 COMPLETE 도달" if ok else "❌ FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
