#!/usr/bin/env python3
"""저장된 프레임에 Phase 1 모델 2개를 돌리고 결과를 그려 저장한다."""
from __future__ import annotations
import argparse, pathlib, sys
import numpy as np, cv2
from ultralytics import YOLO

ROOT = pathlib.Path(__file__).resolve().parent.parent
PIECE_W = ROOT / "runs/phase1/piece_pilot/weights/best.pt"
BOARD_W = ROOT / "runs/phase1/board_pilot/weights/best.pt"


def run(img_path: pathlib.Path, out_path: pathlib.Path, imgsz: int = 640, conf: float = 0.25):
    im = cv2.imread(str(img_path))
    if im is None:
        sys.exit(f"이미지를 읽을 수 없다: {img_path}")
    vis = im.copy()
    H, W = im.shape[:2]
    print(f"입력 {W}x{H}  평균밝기 {im.mean():.1f}/255")

    piece = YOLO(str(PIECE_W)); board = YOLO(str(BOARD_W))

    # --- board pose ---
    rb = board.predict(str(img_path), imgsz=imgsz, conf=conf, verbose=False)[0]
    print(f"\n[board] 검출 {len(rb.boxes)}개")
    corners = None
    if len(rb.boxes):
        c = rb.boxes.conf.cpu().numpy()
        print(f"        conf {c.max():.3f}")
        if rb.keypoints is not None and len(rb.keypoints):
            corners = rb.keypoints.xy.cpu().numpy()[0]
            kc = rb.keypoints.conf
            kc = kc.cpu().numpy()[0] if kc is not None else np.full(len(corners), np.nan)
            print("        corner:")
            for i, ((x, y), s) in enumerate(zip(corners, kc)):
                print(f"          {i}: ({x:7.1f}, {y:7.1f})  conf {s:.3f}")
    else:
        print("        → 보드를 찾지 못했다")

    if corners is not None and len(corners) >= 4:
        src = np.array(corners[:4], dtype=np.float32)
        dst = np.array([[0, 0], [400, 0], [400, 400], [0, 400]], dtype=np.float32)
        Hm = cv2.getPerspectiveTransform(dst, src)
        # 8x8 격자선
        for i in range(9):
            t = i * 50.0
            for a, b in (([0, t], [400, t]), ([t, 0], [t, 400])):
                p = cv2.perspectiveTransform(np.array([[a, b]], dtype=np.float32), Hm)[0]
                cv2.line(vis, tuple(p[0].astype(int)), tuple(p[1].astype(int)), (0, 200, 255), 1, cv2.LINE_AA)
        for i, (x, y) in enumerate(src):
            cv2.circle(vis, (int(x), int(y)), 9, (0, 0, 255), -1)
            cv2.putText(vis, str(i), (int(x) + 12, int(y) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2, cv2.LINE_AA)

    # --- piece seg ---
    rp = piece.predict(str(img_path), imgsz=imgsz, conf=conf, verbose=False)[0]
    n = len(rp.boxes)
    print(f"\n[piece] 검출 {n}개")
    if n:
        cf = rp.boxes.conf.cpu().numpy()
        print(f"        conf min={cf.min():.3f} max={cf.max():.3f} mean={cf.mean():.3f}")
        if rp.masks is not None:
            overlay = vis.copy()
            for poly in rp.masks.xy:
                cv2.fillPoly(overlay, [poly.astype(np.int32)], (80, 255, 80))
            vis = cv2.addWeighted(overlay, 0.35, vis, 0.65, 0)
        for box in rp.boxes.xyxy.cpu().numpy().astype(int):
            cv2.rectangle(vis, (box[0], box[1]), (box[2], box[3]), (0, 255, 0), 2)
    else:
        print("        → 물체를 찾지 못했다")

    cv2.putText(vis, f"board:{len(rb.boxes)}  piece:{n}  imgsz={imgsz}", (16, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 3, cv2.LINE_AA)
    cv2.putText(vis, f"board:{len(rb.boxes)}  piece:{n}  imgsz={imgsz}", (16, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 1, cv2.LINE_AA)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), vis)
    print(f"\n저장: {out_path}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("image", type=pathlib.Path)
    ap.add_argument("-o", "--out", type=pathlib.Path, default=None)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--conf", type=float, default=0.25)
    a = ap.parse_args()
    run(a.image, a.out or a.image.with_name(a.image.stem + "_det.png"), a.imgsz, a.conf)
