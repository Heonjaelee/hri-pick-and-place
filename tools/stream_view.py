#!/usr/bin/env python3
"""
oCamS 영상을 보면서 Phase 1 모델을 돌린다.

영상 소스는 자동으로 고른다.
  - video_stream.py 가 떠 있으면 그 스트림에 붙는다 (Quest 테스트와 동시 사용 가능)
  - 없으면 카메라를 직접 연다
/dev/video0 은 한 프로세스만 열 수 있어서 이렇게 나눴다.

키:
  d  검출 on/off      r  ROI 모드 on/off (마우스 드래그로 지정)
  g  격자 on/off      m  보드 밖 물체 숨김 on/off
  f  칸 기반 코너 보정 on/off  (초록=보정, 빨강=모델 원본)
  o  카메라 높이 가이드 on/off  (기본 off. 흰 점선 = 목표 크기, 회색 = 허용 범위)
  i  무시한 보드(ignored) 표시 on/off  (기본 off)
  k  렌즈 왜곡 보정 on/off  (기본 on, config/camera_left.yaml)
  c  선택 취소 (출발 물체 선택 해제)
  p  물체 검출 방식 전환  color(색 기반) ↔ yolo
  y  모델 원본 격자(빨강) 표시 on/off  (기본 off — 보정된 초록 격자만 보인다)

--input 을 주면 헤드셋 입력(8766)을 직접 받아, 앱이 확정한 선택을
칸/물체로 바꾸고 명령을 results/selections.jsonl 에 기록한다.
(quest_monitor.py 와 같은 포트라 동시에 띄우지 않는다)
  v  Quest로 보내는 화면 전환  clean → raw → debug

--quest 를 주면 이 뷰어가 Quest(VideoReceiver.cs)에 영상을 보낸다 (기본 포트 8765).
  clean : 초록 격자 + 인식된 말만 (실험용)
  raw   : 카메라 원본
  debug : PC 화면과 동일 (상태 글자·가이드 포함)
video_stream.py 와 같은 포트를 쓰므로 동시에 띄우지 않는다.
  s  현재 프레임 저장  q  종료

보드가 여러 개 잡히면 conf가 가장 높은 것 하나만 "활성"(빨강)으로 쓰고
나머지는 회색으로 표시한다. 파이프라인은 보드 하나를 전제한다.
"""
from __future__ import annotations

import argparse
import asyncio
import pathlib
import queue
import sys
import threading
import time

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))          # perception 패키지
sys.path.insert(0, str(ROOT / "tools"))

state = {"frame": None, "roi": None, "drag": None, "stop": False, "n": 0, "error": None}


def stream_available(url: str) -> bool:
    async def probe() -> bool:
        import websockets
        try:
            async with websockets.connect(url, open_timeout=1.5, max_size=2 ** 22) as ws:
                await asyncio.wait_for(ws.recv(), timeout=2.0)
                return True
        except Exception:
            return False
    return asyncio.run(probe())


def stream_receiver(url: str) -> None:
    async def run() -> None:
        import websockets
        while not state["stop"]:
            try:
                async with websockets.connect(url, max_size=2 ** 22) as ws:
                    while not state["stop"]:
                        data = await asyncio.wait_for(ws.recv(), timeout=5.0)
                        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            state["frame"] = img
                            state["n"] += 1
            except Exception as exc:
                if state["stop"]:
                    break
                print(f"스트림 끊김, 재연결 대기 ({type(exc).__name__})")
                await asyncio.sleep(1.0)
    asyncio.run(run())


def camera_receiver(device: str, gamma: float) -> None:
    sys.path.insert(0, str(ROOT / "tools"))
    import ocams
    lut = np.array([((i / 255.0) ** gamma) * 255 for i in range(256)]).astype(np.uint8)
    try:
        cap = ocams.open_camera(device)
    except RuntimeError as exc:
        print(f"카메라를 열 수 없다: {exc}", file=sys.stderr)
        state["error"] = str(exc)
        return
    gains = None
    try:
        while not state["stop"]:
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.005)
                continue
            left, _ = ocams.separate_stereo(frame)
            img = ocams.to_bgr(left)
            if gains is None:
                gains = ocams.gray_world_gains(img)
            img = cv2.LUT(ocams.apply_gains(img, gains), lut)
            state["frame"] = img
            state["n"] += 1
    finally:
        cap.release()


def on_mouse(event, x, y, flags, _):
    if event == cv2.EVENT_LBUTTONDOWN:
        state["drag"] = (x, y)
    elif event == cv2.EVENT_LBUTTONUP and state["drag"]:
        x0, y0 = state["drag"]
        x1, x2 = sorted((x0, x))
        y1, y2 = sorted((y0, y))
        if x2 - x1 > 30 and y2 - y1 > 30:
            state["roi"] = (x1, y1, x2, y2)
            print(f"ROI = {state['roi']}")
        state["drag"] = None


def put_label(img, text, org, color=(255, 255, 255), scale=0.62, bg_alpha=0.6):
    """배경 상자 위에 글자를 쓴다. (굵은 외곽선 방식은 글자 간격이 달라져 겹쳐 보인다)"""
    (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    x, y = org
    x0, y0, x1, y1 = x - 6, y - th - 6, x + tw + 6, y + base + 4
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(img.shape[1], x1), min(img.shape[0], y1)
    if x1 > x0 and y1 > y0:
        roi = img[y0:y1, x0:x1]
        img[y0:y1, x0:x1] = (roi * (1 - bg_alpha)).astype(img.dtype)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def grid_lines(img, q, color, thick=1):
    M = cv2.getPerspectiveTransform(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32),
                                    np.float32(q))
    for k in range(9):
        for a, b in (([0, k], [8, k]), ([k, 0], [k, 8])):
            p = cv2.perspectiveTransform(np.array([[a, b]], np.float32), M)[0]
            cv2.line(img, tuple(p[0].astype(int)), tuple(p[1].astype(int)), color, thick, cv2.LINE_AA)


STATE_COLOR = {"IDLE": (220, 220, 220), "SRC": (0, 255, 0), "READY": (0, 255, 0),
               "PICKING": (0, 165, 255), "HOLDING": (255, 220, 0), "PLACING": (0, 165, 255),
               "STOPPED": (0, 0, 255), "RECOVERING": (0, 165, 255)}


def render_quest_clean(img, quad, pieces, scale=1.0, sel=None):
    """Quest 사용자에게 보여줄 화면: 격자와 인식된 말, 그리고 지금 선택된 물체·목적지.
    구도는 원본 그대로 (Quest 가 화면 UV 를 만들고 PC 가 원본 해상도로 되돌리므로 자르면 안 된다).
    scale 은 송신 시 축소 배율 — 줄어든 뒤에도 선·글자가 보이도록 두께를 키운다.

    선택 표시가 없으면 헤드셋 사용자는 무엇이 골라졌는지 볼 수 없어서,
    「물체와 목적지가 정해진 상태에서 주먹」이라는 조건을 확인할 방법이 없다."""
    out = img.copy()
    k = 1.0 / max(scale, 1e-3)
    thick = max(2, int(round(2 * k)))
    if quad is not None:
        grid_lines(out, quad, (255, 200, 0), thick)        # 청록 격자
    for poly, box in pieces:
        if poly is not None and len(poly) >= 3:
            cv2.polylines(out, [poly.astype(np.int32)], True, (255, 0, 255), thick, cv2.LINE_AA)
        else:
            cv2.rectangle(out, tuple(box[0]), tuple(box[1]), (255, 0, 255), thick)
    if sel is not None:
        ring = max(3, int(round(2.5 * k)))
        for target, color in ((sel.source, (0, 255, 0)), (sel.destination, (0, 220, 255))):
            if target is not None:
                pt = tuple(int(v) for v in target.point_px)
                cv2.circle(out, pt, int(30), color, ring, cv2.LINE_AA)
        if sel.source is not None and sel.destination is not None:
            cv2.arrowedLine(out, tuple(int(v) for v in sel.source.point_px),
                            tuple(int(v) for v in sel.destination.point_px),
                            (0, 220, 255), ring, cv2.LINE_AA, tipLength=0.08)
        # 위쪽 띠: 지금 무엇을 하면 되는지 (영문 — 기본 글꼴은 한글을 못 그린다)
        fs = 0.55 * k
        ft = max(1, int(round(1.2 * k)))
        text = f"{sel.state}: {sel.hint}"
        (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, fs, ft)
        band = th + base + int(14 * k)
        out[:band] = (out[:band] * 0.35).astype(out.dtype)
        cv2.putText(out, text, (int(10 * k), th + int(6 * k)), cv2.FONT_HERSHEY_SIMPLEX,
                    fs, STATE_COLOR.get(sel.state, (255, 255, 255)), ft, cv2.LINE_AA)
    return out


def dashed_square(img, center, side, color, thick=1, dash=14, gap=9):
    cx, cy = center
    h = side / 2.0
    pts = [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]
    for i in range(4):
        (x0, y0), (x1, y1) = pts[i], pts[(i + 1) % 4]
        length = float(np.hypot(x1 - x0, y1 - y0))
        s = 0.0
        while s < length:
            e = min(s + dash, length)
            a = (int(x0 + (x1 - x0) * s / length), int(y0 + (y1 - y0) * s / length))
            b = (int(x0 + (x1 - x0) * e / length), int(y0 + (y1 - y0) * e / length))
            cv2.line(img, a, b, color, thick, cv2.LINE_AA)
            s += dash + gap


def draw_height_guide(vis, quad, board_mm, fy, target_h, h_range):
    """목표 높이에서 보드가 보여야 할 크기를 화면 중앙에 그리고, 현재 높이를 추정한다."""
    H, W = vis.shape[:2]
    center = (W / 2.0, H / 2.0)
    target_px = fy * board_mm / target_h
    lo_px = fy * board_mm / h_range[1]      # 높이 상한 → 보드가 가장 작게
    hi_px = fy * board_mm / h_range[0]      # 높이 하한 → 보드가 가장 크게
    dashed_square(vis, center, lo_px, (140, 140, 140), 1)
    dashed_square(vis, center, hi_px, (140, 140, 140), 1)
    dashed_square(vis, center, target_px, (255, 255, 255), 2)
    cv2.drawMarker(vis, (int(center[0]), int(center[1])), (255, 255, 255),
                   cv2.MARKER_CROSS, 18, 1, cv2.LINE_AA)
    put_label(vis, f"target {target_px:.0f}px @ {target_h:.0f}mm",
              (int(center[0] - target_px / 2), int(center[1] - target_px / 2) - 10), scale=0.55)

    if quad is None:
        return "height: board not found", (0, 170, 255)
    q = np.float32(quad)
    sides = [np.linalg.norm(q[(i + 1) % 4] - q[i]) for i in range(4)]
    side_px = float(np.mean(sides))
    est_h = fy * board_mm / side_px
    bc = q.mean(axis=0)
    off = bc - np.array(center)
    cv2.arrowedLine(vis, (int(center[0]), int(center[1])), (int(bc[0]), int(bc[1])),
                    (0, 170, 255), 1, cv2.LINE_AA, tipLength=0.15) if np.hypot(*off) > 15 else None

    if est_h > h_range[1]:
        verdict, color = f"LOWER {est_h - target_h:.0f}mm", (0, 90, 255)
    elif est_h < h_range[0]:
        verdict, color = f"RAISE {target_h - est_h:.0f}mm", (0, 90, 255)
    else:
        verdict, color = "HEIGHT OK", (0, 220, 0)
    msg = (f"board {side_px:.0f}px -> cam ~{est_h:.0f}mm | target {target_h:.0f} "
           f"({h_range[0]:.0f}-{h_range[1]:.0f}): {verdict} | center off {off[0]:+.0f},{off[1]:+.0f}px")
    return msg, color


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="ws://127.0.0.1:8765")
    ap.add_argument("--every", type=int, default=3, help="N프레임마다 검출")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--device", default="/dev/video0")
    ap.add_argument("--gamma", type=float, default=0.55)
    ap.add_argument("--source", choices=["auto", "stream", "camera"], default="auto")
    ap.add_argument("--board-mm", type=float, default=280.0,
                    help="지금 화면에 있는 보드의 실제 한 변 길이 (calib.io A3 8x8, 칸 35mm → 280)")
    ap.add_argument("--target-height", type=float, default=521.0,
                    help="카메라 고정 높이 mm (2026-09-17, 왜곡 보정 영상 기준 521, 자 실측과 3%% 이내). "
                         "가이드는 카메라가 밀렸는지 감시한다")
    ap.add_argument("--height-range", type=float, nargs=2, default=(505.0, 537.0),
                    help="허용 범위 (기본 ±3%%)")
    ap.add_argument("--no-undistort", action="store_true", help="렌즈 왜곡 보정을 끈다")
    ap.add_argument("--piece-height", type=float, default=0.0,
                    help="물체 높이 mm. 주면 바닥 접점을 기하로 계산한다 (0=실루엣으로 추정)")
    ap.add_argument("--camera-height", type=float, default=636.0, help="보드 면 기준 카메라 높이 mm (2026-10-20 카메라 이동 후 636)")
    ap.add_argument("--pieces", choices=["color", "yolo"], default="color",
                    help="물체 검출 방식. color=보드 칸 색에서 벗어난 영역 (학습 불필요, 물체 색 자동 학습)")
    ap.add_argument("--input", action="store_true", help="헤드셋 입력(8766)을 받아 선택을 명령으로 만든다")
    ap.add_argument("--input-port", type=int, default=8766)
    ap.add_argument("--commands", default=str(ROOT / "results/selections.jsonl"))
    ap.add_argument("--execute", action="store_true",
                    help="확정된 명령을 로봇으로 실행한다 (교정이 measured 여야 함)")
    ap.add_argument("--execute-stale", action="store_true",
                    help="신뢰할 수 없는 교정으로도 실행한다 (배선 시험용)")
    ap.add_argument("--gesture-hold", type=float, default=0.5,
                    help="제스처를 이 시간(초) 이상 유지해야 인정")
    ap.add_argument("--gesture-gap", type=float, default=0.2,
                    help="명령 제스처 사이에 이 시간(초) 이상 손을 풀어야 다음을 받는다. 0 이면 끔")
    ap.add_argument("--execute-speed", type=float, default=0.0,
                    help="로봇 이동 속도 mm/s. 0 = 드라이버 속도(50%%)로 그냥 간다 — 기본")
    ap.add_argument("--plan", action="store_true",
                    help="경로 계획기 1단계: 작업환경 스냅샷으로 접근 yaw·높이를 정해 실행 (--execute 와 함께)")
    ap.add_argument("--grasp-raise-mm", type=float, default=32.0,
                    help="보드면보다 이만큼 위에서 집는다 (30mm 가림막 실험). 0 = 예전 높이")
    ap.add_argument("--fy", type=float, default=None,
                    help="세로 초점거리 px. 생략하면 config/camera_left.yaml, 없으면 옛 값 1138.6")
    ap.add_argument("--quest", action="store_true", help="Quest로 영상 송신")
    ap.add_argument("--quest-port", type=int, default=8765)
    ap.add_argument("--quest-overlay", choices=["clean", "raw", "debug"], default="clean")
    ap.add_argument("--quest-quality", type=int, default=75)
    ap.add_argument("--quest-fps", type=float, default=30.0)
    ap.add_argument("--quest-width", type=int, default=0, help="송신 최대 폭 (0=원본)")
    ap.add_argument("--quest-max-bytes", type=int, default=0, help="JPEG 한 장 최대 크기 (0=제한 없음)")
    ap.add_argument("--quest-legacy", action="store_true",
                    help="현재 Hri_Quest 앱 호환: 640px 폭, 한 장 7800바이트 이하 "
                         "(앱의 웹소켓이 8KB 넘는 메시지를 깨뜨림)")
    args = ap.parse_args()

    if args.fy is None:
        sys.path.insert(0, str(ROOT / "tools"))
        import calib_core
        calib = calib_core.load_yaml(ROOT / "config/camera_left.yaml")
        if calib is not None:
            args.fy = float(calib["K"][1, 1])
            print(f"초점거리: config/camera_left.yaml  fy={args.fy:.1f}  (RMS {calib['rms']:.3f}px)")
        else:
            args.fy = 1138.6
            print("초점거리: 옛 left.yaml 값 1138.6 사용 — 신뢰도 낮음. tools/calibrate_camera.py 로 다시 잡을 것")

    sys.path.insert(0, str(ROOT / "tools"))
    from undistort import Undistorter
    undistorter = None if args.no_undistort else Undistorter.from_config()
    if undistorter is not None:
        print(f"왜곡 보정: 켬 (config/camera_left.yaml, k1 {undistorter.D[0]:+.3f} k2 {undistorter.D[1]:+.3f})")
    elif not args.no_undistort:
        print("왜곡 보정: config/camera_left.yaml 없음 → 원본 영상 사용")
    use_undistort = undistorter is not None

    from ultralytics import YOLO
    piece = YOLO(str(ROOT / "runs/phase1/piece_pilot/weights/best.pt"))
    board = YOLO(str(ROOT / "runs/phase1/board_pilot/weights/best.pt"))

    source = args.source
    quest_conflict = args.quest and f":{args.quest_port}" in args.url
    if source == "auto":
        if quest_conflict:
            source = "camera"
        else:
            source = "stream" if stream_available(args.url) else "camera"
    if source == "stream" and quest_conflict:
        print(f"--quest 는 포트 {args.quest_port} 를 직접 연다. 같은 포트의 스트림을 소스로 쓸 수 없다.",
              file=sys.stderr)
        return 1
    if source == "stream":
        print(f"영상 소스: 스트림 {args.url}  (video_stream.py 사용 중)")
        threading.Thread(target=stream_receiver, args=(args.url,), daemon=True).start()
    else:
        print(f"영상 소스: 카메라 {args.device} 직접")
        threading.Thread(target=camera_receiver, args=(args.device, args.gamma),
                         daemon=True).start()

    for _ in range(100):
        if state["frame"] is not None or state.get("error"):
            break
        time.sleep(0.05)
    if state["frame"] is None:
        if source == "camera":
            print("카메라에서 프레임을 받지 못했다. 다른 프로그램(video_stream.py, 다른 뷰어)이 "
                  "/dev/video0 을 쓰고 있는지 확인할 것:  fuser -v /dev/video0", file=sys.stderr)
        else:
            print(f"{args.url} 에서 영상을 받지 못했다.", file=sys.stderr)
        return 1

    broadcaster = None
    overlay_modes = ["clean", "raw", "debug"]
    quest_overlay = args.quest_overlay
    if args.quest:
        sys.path.insert(0, str(ROOT / "tools"))
        from jpeg_broadcaster import JpegBroadcaster
        qw, qb = args.quest_width, args.quest_max_bytes
        if args.quest_legacy:
            qw, qb = qw or 640, qb or 7800
        broadcaster = JpegBroadcaster(port=args.quest_port, fps=args.quest_fps,
                                      quality=args.quest_quality, max_width=qw, max_bytes=qb)
        if not broadcaster.start():
            print(f"Quest 영상 서버 시작 실패 (포트 {args.quest_port}): {broadcaster.error}\n"
                  "video_stream.py 가 떠 있으면 먼저 끌 것.", file=sys.stderr)
            return 1
        print(f"Quest 영상 송신: ws://0.0.0.0:{args.quest_port}  화면={quest_overlay}"
              + (f"  폭≤{qw}px" if qw else "") + (f"  한 장≤{qb}B" if qb else ""))
        print(f"  Quest VideoReceiver.pcAddress = ws://10.8.143.41:{args.quest_port}")

    bridge = None
    if args.input:
        import asyncio, json as _json
        from selection_bridge import SelectionBridge
        from perception.input.quest_adapter import AdapterConfig, QuestAdapter
        from perception.input.websocket_server import QuestInputServer
        bridge = SelectionBridge((1280, 720), board_mm=args.board_mm,
                                 hold_s=args.gesture_hold, neutral_gap_s=args.gesture_gap)
        # 작업환경 스냅샷: READY 동안 모으다가 주먹(pick) 순간 고정 → results/workspace/
        from workspace import WorkspaceRecorder
        ws_rec = WorkspaceRecorder(args.board_mm, args.piece_height or 48.0)
        ws_snap = None
        ilog_path = ROOT / "results/interaction_log.jsonl"

        def log_event(ev):
            """상태 전이·선택·제스처·로봇 결과. 매번 새로 열어 쓴다."""
            with open(ilog_path, "a", encoding="utf-8") as fh:
                fh.write(_json.dumps(ev, ensure_ascii=False, default=str) + "\n")
                fh.flush()
                import os as _os
                _os.fsync(fh.fileno())
        cmd_path = pathlib.Path(args.commands)
        cmd_path.parent.mkdir(parents=True, exist_ok=True)

        def log_command(cmd):
            """열어둔 핸들 대신 매번 새로 열어 쓴다 (중간에 파일이 비워져도 안전)."""
            with open(cmd_path, "a", encoding="utf-8") as fh:
                fh.write(_json.dumps(cmd.to_dict(), ensure_ascii=False) + "\n")
                fh.flush()
                import os as _os
                _os.fsync(fh.fileno())

        def _serve():
            adapter = QuestAdapter(AdapterConfig(1280, 720))
            server = QuestInputServer(adapter, lambda r, m: bridge.feed(r, m),
                                      host="0.0.0.0", port=args.input_port)
            # 헤드셋이 보낸 원본 패킷 전부 (tracking + hand_joints) — 평가용. 판정이 아니라 원시값을 남긴다.
            pkt_path = ROOT / f"results/quest_packets_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
            pkt_fh = open(pkt_path, "a", encoding="utf-8")
            print(f"헤드셋 원본 패킷 기록: {pkt_path}")

            def record_raw(raw):
                text = raw if isinstance(raw, str) else raw.decode("utf-8", "replace")
                try:
                    _json.loads(text)
                    body = text
                except ValueError:
                    body = _json.dumps(text, ensure_ascii=False)
                pkt_fh.write(f'{{"t_pc":{time.time():.4f},"pkt":{body}}}\n')
                if server.stats.received % 30 == 0:
                    pkt_fh.flush()
            server.on_raw = record_raw

            async def run():
                import websockets
                async with websockets.serve(server.handler, "0.0.0.0", args.input_port):
                    await asyncio.Future()
            asyncio.run(run())

        threading.Thread(target=_serve, daemon=True).start()
        print(f"헤드셋 입력 수신: ws://0.0.0.0:{args.input_port}   명령 기록: {args.commands}")

    executor = None
    if args.execute:
        from robot_exec import BoardToRobot, Executor
        try:
            tf = BoardToRobot.load(allow_stale=args.execute_stale)
        except (RuntimeError, FileNotFoundError) as e:
            print(f"\n로봇 실행을 켤 수 없다:\n{e}\n", file=sys.stderr)
            return 1
        executor = Executor(tf, speed=args.execute_speed,
                            grasp_raise=args.grasp_raise_mm / 1000.0, plan=args.plan)
        if args.plan:
            print("  경로 계획기 켬 — 작업환경 스냅샷이 없으면 집지 않는다")
        res = (tf.meta.get("residual_mm") or {}).get("mean")
        print(f"로봇 실행 켬 — 교정 status={tf.meta.get('status')} 잔차 {res} mm, "
              f"속도 {args.execute_speed} mm/s, 집는 높이 보드면 +{args.grasp_raise_mm:.0f} mm")
        if tf.meta.get("status") != "measured":
            print("  ★ 이 교정은 신뢰할 수 없다. 배선 시험 용도로만 쓸 것.", file=sys.stderr)
        print("  x = 정지   h = 정지 후 복구   c = 초기화")
        if bridge is not None:
            import math as _math
            from place_calib import SAFE_RADIUS as _SAFE_R
            bridge.reachable = lambda bm: _math.hypot(*tf.robot_mm(bm)) <= _SAFE_R
    last_msg, last_robot_status = None, None

    win = "oCamS + Phase1  [d]etect [r]oi [g]rid [s]ave [q]uit"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 720)
    cv2.setMouseCallback(win, on_mouse)

    detect = True; use_roi = False; grid = True; mask_board = True; refit = True; guide = False; show_ignored = False; show_raw = False
    piece_mode = args.pieces
    import color_pieces
    height_est = color_pieces.HeightEstimator()
    sys.path.insert(0, str(ROOT / "tools"))
    from board_refit import BoardTracker
    tracker = BoardTracker()
    i = 0; last = {"b": None, "p": None}

    def save_shot(img, vis) -> str:
        """data/ocams/view_YYYYmmdd_HHMMSS[_n].png 로 저장한다. 기존 파일은 덮어쓰지 않는다.
        (예전에는 view_000, view_001 … 을 실행마다 0 부터 다시 써서 지난 사진을 덮어썼다.)"""
        d = ROOT / "data/ocams"
        stem = time.strftime("view_%Y%m%d_%H%M%S")
        n, name = 0, stem
        while (d / f"{name}.png").exists():
            n += 1
            name = f"{stem}_{n}"
        cv2.imwrite(str(d / f"{name}.png"), img)
        cv2.imwrite(str(d / f"{name}_det.png"), vis)
        return f"{name}.png"
    fps_t = time.monotonic(); fps_n = state["n"]; fps = 0.0
    snap_trigger = ROOT / "data/ocams/.snap"      # 이 파일이 생기면 한 장 저장 (원격 디버깅용)
    # 평가 실험: 진행 화면의 사진 요청 처리와 출발 물체·도착 칸 표시 (텔레옵 영상과 같은 코드)
    from experiment.live import Live
    live = Live("viewer")
    last_status = ""; last_status_t = 0.0
    print(__doc__)

    while True:
        img = state["frame"]
        if img is None:
            time.sleep(0.01)
            continue
        if use_undistort:
            # 이후 검출·격자·Quest 송신이 모두 펴진 영상 기준이다
            img = undistorter(img)
        vis = img.copy()
        H, W = img.shape[:2]
        x1, y1, x2, y2 = state["roi"] or (0, 0, W, H)
        if use_roi and state["roi"]:
            cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 200, 0), 2)
        sub = img[y1:y2, x1:x2] if (use_roi and state["roi"]) else img

        i += 1
        detect_tick = False
        refit_info = ""
        if detect and i % args.every == 0:
            detect_tick = True
            sz = 640 if (use_roi and state["roi"]) else 1280
            last["b"] = board.predict(sub, imgsz=sz, conf=args.conf, verbose=False)[0]
            last["p"] = piece.predict(sub, imgsz=sz, conf=args.conf, verbose=False)[0]

        nb = npc = n_in = 0
        quad = None
        quest_pieces = []
        if detect and last["b"] is not None:
            rb, rp = last["b"], last["p"]
            nb, npc = len(rb.boxes), len(rp.boxes)
            off = np.array([x1, y1]) if (use_roi and state["roi"]) else np.array([0, 0])
            quad = None
            if nb and rb.keypoints is not None and len(rb.keypoints):
                kps = rb.keypoints.xy.cpu().numpy() + off
                confs = rb.boxes.conf.cpu().numpy()
                best = int(np.argmax(confs))
                for j, other in enumerate(kps):
                    if not show_ignored or j == best or len(other) < 4:
                        continue
                    cv2.polylines(vis, [other[:4].astype(np.int32)], True, (150, 150, 150), 1, cv2.LINE_AA)
                    cv2.putText(vis, f"board {confs[j]:.2f} (ignored)", tuple(other[0].astype(int) + [0, -8]),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 150, 150), 1, cv2.LINE_AA)
                c = kps[best]
                raw_quad = c[:4].astype(np.float32) if len(c) >= 4 else None
                quad = raw_quad
                if refit and raw_quad is not None:
                    if detect_tick:
                        last["refit"] = tracker.update(img, raw_quad)
                    rq, used_sq, fresh = last.get("refit") or (None, 0, False)
                    if rq is not None:
                        quad = rq
                        refit_info = (f"refit:{used_sq}/32 [{tracker.source}]"
                                      + ("" if fresh else " (hold)"))
                    else:
                        refit_info = f"refit:FAIL({used_sq})"

                def draw_grid(q, color, thick):
                    M = cv2.getPerspectiveTransform(
                        np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32), q)
                    for k in range(9):
                        for a, b in (([0, k], [8, k]), ([k, 0], [k, 8])):
                            p = cv2.perspectiveTransform(np.array([[a, b]], np.float32), M)[0]
                            cv2.line(vis, tuple(p[0].astype(int)), tuple(p[1].astype(int)),
                                     color, thick, cv2.LINE_AA)

                locked_grid = quad is not raw_quad
                if grid and raw_quad is not None:
                    if show_raw and locked_grid:
                        draw_grid(raw_quad, (0, 0, 255), 1)       # 모델 원본: 빨강 (기본 숨김)
                    # 보정된 격자가 있으면 그것만, 없으면 모델 값을 주황으로 (미확정 표시)
                    draw_grid(quad, (0, 230, 0) if locked_grid else (0, 170, 255),
                              2 if locked_grid else 1)
                if quad is not None:
                    col = (0, 230, 0) if locked_grid else (0, 170, 255)
                    for px, py in quad:
                        cv2.circle(vis, (int(px), int(py)), 5, col, -1)
            locked = quad is not None and quad is not raw_quad     # 보정된 격자일 때만 신뢰
            if piece_mode == "color" and locked:
                if detect_tick:
                    try:
                        found, _occ, _dbg = color_pieces.detect(
                            img, quad, K=(undistorter.K if undistorter is not None else None),
                            camera_height_mm=args.camera_height, board_mm=args.board_mm,
                            piece_height_mm=args.piece_height or None,
                            height_estimator=height_est)
                    except Exception as exc:
                        found = []
                        refit_info += f" color실패({type(exc).__name__})"
                    last["color"] = found
                    if bridge is not None and bridge.state == "READY":
                        from workspace import pieces_board_mm
                        ws_rec.observe(pieces_board_mm([cp.center_px for cp in found], quad,
                                                       args.board_mm),
                                       used_sq, executor.arm_at_zero() if executor else None)
                found = last.get("color") or []
                npc = n_in = len(found)
                ov = vis.copy()
                for cp in found:
                    poly = np.int32(cp.polygon_px)
                    cv2.fillPoly(ov, [poly], (0, 255, 0))
                    cv2.polylines(vis, [poly], True, (0, 255, 0), 2, cv2.LINE_AA)
                    base = tuple(np.int32(cp.center_px))
                    if cp.silhouette_center_px is not None:
                        cv2.arrowedLine(vis, tuple(np.int32(cp.silhouette_center_px)), base,
                                        (0, 140, 255), 1, cv2.LINE_AA, tipLength=0.35)
                    cv2.drawMarker(vis, base, (0, 140, 255), cv2.MARKER_CROSS, 12, 2)
                    tag = cp.square
                    if cp.est_height_mm and cp.est_diameter_mm:
                        tag += f" h{cp.est_height_mm:.0f} d{cp.est_diameter_mm:.0f}"
                    put_label(vis, tag, (base[0] + 10, base[1] - 8), (0, 140, 255), scale=0.5)
                    quest_pieces.append((cp.polygon_px, np.int32([cp.center_px, cp.center_px])))
                vis = cv2.addWeighted(ov, 0.30, vis, 0.70, 0)
            elif piece_mode == "color":
                last["color"] = []
                refit_info += " (격자 미확정 → 물체 검출 보류)"
            elif npc:
                boxes = rp.boxes.xyxy.cpu().numpy()
                polys = rp.masks.xy if rp.masks is not None else [None] * len(boxes)
                ov = vis.copy()
                for bx, poly in zip(boxes, polys):
                    bx = bx.reshape(2, 2) + off
                    center = tuple(float(v) for v in bx.mean(axis=0))
                    inside = quad is not None and cv2.pointPolygonTest(quad, center, False) >= 0
                    n_in += int(inside)
                    if inside:
                        quest_pieces.append((None if poly is None else poly + off, bx.astype(int)))
                    if mask_board and quad is not None and not inside:
                        continue
                    color = (0, 255, 0) if inside else (0, 140, 255)
                    if poly is not None:
                        cv2.fillPoly(ov, [(poly + off).astype(np.int32)], color)
                    b = bx.astype(int)
                    cv2.rectangle(vis, tuple(b[0]), tuple(b[1]), color, 2)
                vis = cv2.addWeighted(ov, 0.35, vis, 0.65, 0)

        now = time.monotonic()
        if now - fps_t >= 1.0:
            fps = (state["n"] - fps_n) / (now - fps_t)
            fps_t, fps_n = now, state["n"]

        if bridge is not None:
            if piece_mode == "color":
                centers = [cp.center_px for cp in (last.get("color") or [])]
            else:
                centers = [tuple(np.mean(b.reshape(2, 2), axis=0)) for _, b in quest_pieces]
            # 로봇 결과를 상태 기계에 반영 (상태는 메인 스레드에서만 바꾼다)
            if executor is not None:
                while True:
                    try:
                        kind, res, info = executor.events.get_nowait()
                    except queue.Empty:
                        break
                    bridge.robot_finished(kind, res, info)
                    if kind == "pick" and res == "ok" and ws_snap is not None:
                        ws_snap.mark_picked()
                        ws_snap.save()
            if bridge.state not in ("READY", "PICKING", "HOLDING", "PLACING"):
                ws_rec.reset()                      # 초기화·실패·완료 → 다음 READY 에서 새로 모은다
            for act in bridge.update(quad, centers):
                print(f"  ★ 로봇 {act.kind} {act.tag}", flush=True)
                if act.kind == "pick":
                    ws_snap, why = ws_rec.build(act.source.board_mm if act.source else None,
                                                act.destination.board_mm if act.destination else None)
                    ws_rec.reset()
                    if ws_snap is not None:
                        path = ws_snap.save()
                        print(f"  작업환경 {path.name}: {why}"
                              + "".join(f"  ※ {n}" for n in ws_snap.notes), flush=True)
                    else:
                        print(f"  작업환경 스냅샷 없음: {why}", flush=True)
                    log_event({"t": time.time(), "event": "workspace", "action_id": act.action_id,
                               "snapshot": ws_snap.snapshot_id if ws_snap else None, "why": why})
                if executor is None:
                    # 로봇 없이 흐름만 시험한다 — 즉시 성공으로 처리
                    bridge.robot_finished(act.kind, "ok", {"dry": True})
                    continue
                if act.kind == "pick":
                    executor.set_workspace(ws_snap)
                ok = (executor.submit_pick(act.source.board_mm, act.tag) if act.kind == "pick"
                      else executor.submit_place(act.destination.board_mm, act.tag))
                if not ok:
                    bridge.robot_finished(act.kind, "fail", {"error": "로봇이 다른 동작 중"})
            if bridge.message != last_msg:
                print(f"  [{bridge.state}] {bridge.message}", flush=True)
                last_msg = bridge.message
            for ev in bridge.drain_events():
                log_event(ev)

            def mark(target, color, label):
                pt = tuple(int(v) for v in target.point_px)
                cv2.circle(vis, pt, 18, color, 3, cv2.LINE_AA)
                put_label(vis, f"{label} {target.square}", (pt[0] + 22, pt[1] - 8), color, scale=0.55)
            if bridge.source is not None:
                mark(bridge.source, (0, 255, 0), "OBJ")
            if bridge.destination is not None:
                mark(bridge.destination, (0, 220, 255), "DST")
            if bridge.source is not None and bridge.destination is not None:
                cv2.arrowedLine(vis, tuple(int(v) for v in bridge.source.point_px),
                                tuple(int(v) for v in bridge.destination.point_px),
                                (0, 220, 255), 2, cv2.LINE_AA, tipLength=0.08)
            put_label(vis, f"[{bridge.state}] {bridge.hint}", (16, 104),
                      STATE_COLOR.get(bridge.state, (255, 255, 255)), scale=0.6)
            put_label(vis, "gesture: " + ("+".join(bridge.active_labels) or "-"),
                      (16, 152), (200, 200, 200), scale=0.5)
        if executor is not None:
            put_label(vis, "robot: " + ("BUSY" if executor.busy else "idle"), (16, 128),
                      (0, 200, 255) if executor.busy else (200, 200, 200), scale=0.6)
            if executor.status != last_robot_status:
                print(f"  로봇: {executor.status}", flush=True)
                last_robot_status = executor.status

        guide_msg = ""
        if guide:
            cur_quad = quad if (detect and last["b"] is not None) else None
            guide_msg, guide_color = draw_height_guide(
                vis, cur_quad, args.board_mm, args.fy, args.target_height, args.height_range)
            put_label(vis, guide_msg, (16, 68), guide_color)

        hud = (f"{fps:4.1f}fps  {'UNDIST' if use_undistort else 'RAW'}  det:{'ON' if detect else 'off'}  "
               f"roi:{'ON' if use_roi and state['roi'] else 'off'}  |  "
               f"board:{nb} {refit_info}  piece[{piece_mode}]:{n_in}"
               + (f" h~{height_est.value:.0f}mm" if piece_mode == "color" and height_est.value else "")
               + ("  [m:hide outside]" if mask_board else ""))
        if broadcaster is not None:
            hud += f"  |  quest:{broadcaster.clients} [{quest_overlay}]"
            if broadcaster.clients and broadcaster.last_bytes:
                hud += (f" {broadcaster.last_width}px q{broadcaster.last_quality}"
                        f" {broadcaster.last_bytes/1024:.1f}KB"
                        + (f" drop:{broadcaster.oversize}" if broadcaster.oversize else ""))
        put_label(vis, hud, (16, 32), (255, 255, 255), scale=0.7)

        if broadcaster is not None and broadcaster.clients:
            if quest_overlay == "clean":
                broadcaster.publish(live.draw(render_quest_clean(
                    img, quad, quest_pieces, broadcaster.output_scale(img.shape[1]),
                    sel=bridge), broadcaster.output_scale(img.shape[1])))
            elif quest_overlay == "raw":
                broadcaster.publish(img)
            else:
                broadcaster.publish(vis)

        cv2.imshow(win, live.draw(vis))

        status_line = hud.strip() + ("  ||  " + guide_msg if guide_msg else "")
        if now - last_status_t >= 2.0 and status_line != last_status:
            print(status_line, flush=True)
            last_status, last_status_t = status_line, now

        if live.handle_snapshot(img):
            print("실험 사진 저장", flush=True)
        if snap_trigger.exists():
            snap_trigger.unlink(missing_ok=True)
            name = save_shot(img, vis)
            print(f"저장(트리거): {name}", flush=True)

        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27): break
        elif k == ord("d"): detect = not detect
        elif k == ord("r"): use_roi = not use_roi
        elif k == ord("g"): grid = not grid
        elif k == ord("m"): mask_board = not mask_board
        elif k == ord("f"): refit = not refit
        elif k == ord("o"): guide = not guide
        elif k == ord("i"): show_ignored = not show_ignored
        elif k == ord("y"):
            show_raw = not show_raw
            print(f"모델 원본 격자: {'표시' if show_raw else '숨김'}", flush=True)
        elif k == ord("p"):
            piece_mode = "yolo" if piece_mode == "color" else "color"
            last["color"] = None
            print(f"물체 검출: {piece_mode}", flush=True)
        elif k == ord("c") and bridge is not None:
            bridge.reset()                              # 가위와 같다 (동작 중에는 무시)
        elif k == ord("x"):
            # 긴급 정지는 키보드로만 한다 (2026-09-29 결정). 이동·하강 루프 안에서 즉시 멈춘다.
            if executor is not None and executor.busy:
                executor.abort(); print("  ★★ 정지 요청 (x)", flush=True)
            else:
                print("  (정지할 동작이 없다)", flush=True)
        elif k == ord("h") and bridge is not None:
            if bridge.begin_recover():
                if executor is not None:
                    executor.submit_recover()
                else:
                    bridge.robot_finished("recover", "ok", {"holding": False})
                print("  복구 시작 (h)", flush=True)
            else:
                print(f"  복구는 STOPPED 에서만 (지금 {bridge.state})", flush=True)
        elif k == ord("k") and undistorter is not None:
            use_undistort = not use_undistort
            tracker.locked = None          # 좌표계가 바뀌었으니 격자를 다시 잡는다
            last["refit"] = None
            print(f"왜곡 보정: {'켬' if use_undistort else '끔'}", flush=True)
        elif k == ord("v"):
            quest_overlay = overlay_modes[(overlay_modes.index(quest_overlay) + 1) % 3]
            print(f"Quest 화면: {quest_overlay}", flush=True)
        elif k == ord("s"):
            print(f"저장: {save_shot(img, vis)}")

    state["stop"] = True
    if executor is not None:
        executor.close()
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
