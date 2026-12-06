#!/usr/bin/env python3
"""
oCamS 라이브 뷰어 + Phase 1 모델 오버레이.

키:
  d  검출 오버레이 on/off
  r  ROI(보드 크롭) 모드 on/off   — 보드가 화면 일부만 차지할 때 검출률이 크게 오른다
  b  감마 보정(밝게) on/off
  g  8x8 격자 그리기 on/off
  s  현재 프레임 저장
  q  종료
ROI 모드에서는 마우스로 드래그해 영역을 지정한다.
"""
from __future__ import annotations
import sys, pathlib, time
import numpy as np, cv2

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import ocams

GAMMA_LUT = np.array([((i / 255.0) ** 0.5) * 255 for i in range(256)]).astype(np.uint8)

state = {"roi": None, "drag": None}


def on_mouse(event, x, y, flags, _):
    if event == cv2.EVENT_LBUTTONDOWN:
        state["drag"] = (x, y)
    elif event == cv2.EVENT_LBUTTONUP and state["drag"]:
        x0, y0 = state["drag"]
        x1, y1 = sorted((x0, x))[0], sorted((y0, y))[0]
        x2, y2 = sorted((x0, x))[1], sorted((y0, y))[1]
        if x2 - x1 > 30 and y2 - y1 > 30:
            state["roi"] = (x1, y1, x2, y2)
            print(f"ROI = {state['roi']}")
        state["drag"] = None


def main():
    from ultralytics import YOLO
    piece = YOLO(str(ROOT / "runs/phase1/piece_pilot/weights/best.pt"))
    board = YOLO(str(ROOT / "runs/phase1/board_pilot/weights/best.pt"))

    cap = ocams.open_camera("/dev/video0")
    win = "oCamS Left  [d]etect [r]oi [b]right [g]rid [s]ave [q]uit"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 720)
    cv2.setMouseCallback(win, on_mouse)

    detect = True; use_roi = False; bright = True; grid = True
    gains = None; every = 3; i = 0
    last = {"b": None, "p": None}
    shots = 0
    print(__doc__)

    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            time.sleep(0.01); continue
        lb, _ = ocams.separate_stereo(frame)
        img = ocams.to_bgr(lb)
        if gains is None:
            gains = ocams.gray_world_gains(img)
        img = ocams.apply_gains(img, gains)
        if bright:
            img = cv2.LUT(img, GAMMA_LUT)

        vis = img.copy()
        x1, y1, x2, y2 = state["roi"] or (0, 0, img.shape[1], img.shape[0])
        if use_roi and state["roi"]:
            cv2.rectangle(vis, (x1, y1), (x2, y2), (255, 200, 0), 2)
        sub = img[y1:y2, x1:x2] if use_roi else img

        i += 1
        if detect and i % every == 0:
            sz = 640 if (use_roi and state["roi"]) else 1280
            last["b"] = board.predict(sub, imgsz=sz, conf=0.25, verbose=False)[0]
            last["p"] = piece.predict(sub, imgsz=sz, conf=0.25, verbose=False)[0]

        nb = npc = 0
        if detect and last["b"] is not None:
            rb, rp = last["b"], last["p"]
            nb, npc = len(rb.boxes), len(rp.boxes)
            off = np.array([x1, y1]) if use_roi else np.array([0, 0])
            if nb and rb.keypoints is not None and len(rb.keypoints):
                c = rb.keypoints.xy.cpu().numpy()[0] + off
                if grid and len(c) >= 4:
                    Hm = cv2.getPerspectiveTransform(
                        np.array([[0, 0], [400, 0], [400, 400], [0, 400]], np.float32),
                        np.array(c[:4], np.float32))
                    for k in range(9):
                        t = k * 50.0
                        for a, b in (([0, t], [400, t]), ([t, 0], [t, 400])):
                            p = cv2.perspectiveTransform(np.array([[a, b]], np.float32), Hm)[0]
                            cv2.line(vis, tuple(p[0].astype(int)), tuple(p[1].astype(int)),
                                     (0, 200, 255), 1, cv2.LINE_AA)
                for k, (px, py) in enumerate(c):
                    cv2.circle(vis, (int(px), int(py)), 8, (0, 0, 255), -1)
                    cv2.putText(vis, str(k), (int(px) + 10, int(py) - 6),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2, cv2.LINE_AA)
            if npc:
                if rp.masks is not None:
                    ov = vis.copy()
                    for poly in rp.masks.xy:
                        cv2.fillPoly(ov, [(poly + off).astype(np.int32)], (80, 255, 80))
                    vis = cv2.addWeighted(ov, 0.35, vis, 0.65, 0)
                for bx in rp.boxes.xyxy.cpu().numpy():
                    bx = (bx.reshape(2, 2) + off).astype(int)
                    cv2.rectangle(vis, tuple(bx[0]), tuple(bx[1]), (0, 255, 0), 2)

        hud = (f"det:{'ON' if detect else 'off'}  roi:{'ON' if use_roi and state['roi'] else 'off'}  "
               f"bright:{'ON' if bright else 'off'}  |  board:{nb}  piece:{npc}")
        for col, th in (((0, 0, 0), 4), ((255, 255, 255), 1)):
            cv2.putText(vis, hud, (16, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, th, cv2.LINE_AA)
        cv2.imshow(win, vis)

        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27): break
        elif k == ord("d"): detect = not detect
        elif k == ord("r"): use_roi = not use_roi
        elif k == ord("b"): bright = not bright
        elif k == ord("g"): grid = not grid
        elif k == ord("s"):
            d = ROOT / "data/ocams"; d.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(d / f"shot_{shots:03d}.png"), img)
            cv2.imwrite(str(d / f"shot_{shots:03d}_det.png"), vis)
            print(f"저장: shot_{shots:03d}.png"); shots += 1

    cap.release(); cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
