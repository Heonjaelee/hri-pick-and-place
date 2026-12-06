"""가짜 헤드셋 (앱 v0.4 'controller_input' 형식): baseline_server.py 의 8766 으로 원시 컨트롤러 신호를 보낸다.

usage: fake_controller_input.py <hold_s> [fwd side up yaw [pitch]] [--trigger] [--stop]
  0~hold_s 동안 오른쪽 그립(데드맨)을 쥔다. 0.3 s, 0.6 s 에 왼쪽 X 를 탭 (홈 스위치 두 번).
  1.0 s 부터 오른쪽 스틱 (fwd=stick_y, side=stick_x), 왼쪽 스틱 x=yaw, y=pitch 를 민다.
  --trigger: 오른쪽 트리거를 쥔 채 민다 (z 모드).  --stop: 2.0 s 부터 왼쪽 Y 를 누른다.
"""
import asyncio, json, sys, time, uuid
import websockets

argv = [a for a in sys.argv[1:] if not a.startswith("--")]
flags = {a for a in sys.argv[1:] if a.startswith("--")}
hold = float(argv[0])
fwd, side, up, yaw = (float(v) for v in argv[1:5]) if len(argv) >= 5 else (0.0, 0.0, 0.0, 0.0)
pitch = float(argv[5]) if len(argv) >= 6 else 0.0


def ctrl(**kw):
    d = {"connected": True, "position_tracked": True, "orientation_tracked": True,
         "stick_x": 0.0, "stick_y": 0.0, "trigger": 0.0, "grip": 0.0,
         "stick_pressed": False, "trigger_pressed": False, "grip_pressed": False}
    d.update(kw)
    return d


async def main():
    async with websockets.connect("ws://127.0.0.1:8766") as ws:
        last = {"s": ""}
        challenge = {"c": ""}

        async def reader():
            try:
                async for m in ws:
                    d = json.loads(m)
                    challenge["c"] = d.get("challenge", "")
                    s = f"{d.get('state')} ({d.get('x_m', 0)*1000:.0f},{d.get('y_m', 0)*1000:.0f},{d.get('z_m', 0)*1000:.0f}) yaw{d.get('yaw_deg')}"
                    if s != last["s"]:
                        last["s"] = s
                        print(f"  status: {s}", flush=True)
            except Exception:
                pass
        asyncio.ensure_future(reader())
        seq, x_count, t0 = 0, 0, time.monotonic()
        x_prev = False
        while True:
            t = time.monotonic() - t0
            if t > hold + 1.0:
                break
            on = t < hold
            x_down = on and ((0.3 <= t < 0.4) or (0.6 <= t < 0.7))
            if x_down and not x_prev:
                x_count += 1
            x_prev = x_down
            moving = on and t > 1.0
            trig = 1.0 if ("--trigger" in flags and moving) else 0.0
            sy = (up if trig else fwd) if moving else 0.0
            seq += 1
            pkt = {"type": "controller_input", "protocol": 1, "app_version": "fake", "session_id": uuid.uuid4().hex,
                   "challenge": challenge["c"], "sequence": seq, "sample_sequence": seq,
                   "timestamp_ms": int(time.time() * 1000), "app_focused": True, "app_paused": False,
                   "headset_present": True, "headset_worn": True, "video_connected": False, "video_fresh": False,
                   "status_fresh": True, "pose_space": "unity_tracking_space",
                   "left": ctrl(stick_x=yaw if moving else 0.0, stick_y=pitch if moving else 0.0, button_x=x_down, button_y=("--stop" in flags and on and t > 2.0),
                                button_x_press_count=x_count),
                   "right": ctrl(grip=1.0 if on else 0.0, grip_pressed=on, trigger=trig, trigger_pressed=trig > 0.5,
                                 stick_x=side if moving else 0.0, stick_y=sy, button_a=False, button_b=False)}
            await ws.send(json.dumps(pkt))
            await asyncio.sleep(1 / 24)

asyncio.run(main())
