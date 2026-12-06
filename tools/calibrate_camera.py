#!/usr/bin/env python3
"""
oCamS 왼쪽 카메라 캘리브레이션 (단안, 내부 파라미터).

카메라는 고정하고 **보드를 움직여** 찍는다. 화면 아래 커버리지 격자가
전부 초록이 될 때까지 보드를 화면 구석구석으로, 여러 각도로 옮긴다.

키:
  space  지금 프레임 수동 저장         a  자동 저장 on/off (기본 on)
  z      마지막 저장 취소              c  캘리브레이션 계산 + 저장
  u      왜곡 보정 미리보기 on/off     q  종료

결과: config/camera_left.yaml, 사용한 이미지: data/calib/<시각>/
"""
from __future__ import annotations

import argparse
import datetime as dt
import pathlib
import sys
import time

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import calib_core as cc
import ocams

CELLS = (8, 5)


def put(img, text, org, color=(255, 255, 255), scale=0.62):
    (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)
    x, y = org
    y0, y1 = max(0, y - th - 6), min(img.shape[0], y + base + 4)
    x1 = min(img.shape[1], x + tw + 6)
    img[y0:y1, max(0, x - 6):x1] = (img[y0:y1, max(0, x - 6):x1] * 0.4).astype(img.dtype)
    cv2.putText(img, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def draw_coverage(img, grid, need):
    h, w = img.shape[:2]
    cw, ch = w / CELLS[0], h / CELLS[1]
    ov = img.copy()
    for gy in range(CELLS[1]):
        for gx in range(CELLS[0]):
            n = grid[gy, gx]
            color = (0, 200, 0) if n >= need else (0, 200, 255) if n > 0 else (0, 0, 200)
            x0, y0 = int(gx * cw), int(gy * ch)
            cv2.rectangle(ov, (x0, y0), (int(x0 + cw), int(y0 + ch)), color, -1)
            cv2.putText(img, str(n), (x0 + 6, y0 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255), 1, cv2.LINE_AA)
    return cv2.addWeighted(ov, 0.18, img, 0.82, 0)


def pose_signature(corners, pattern):
    """보드 위치(중심)·크기·기울기를 대략 나타내는 값."""
    p = corners.reshape(pattern[1], pattern[0], 2)
    center = p.reshape(-1, 2).mean(0)
    top, bottom = np.linalg.norm(p[0, -1] - p[0, 0]), np.linalg.norm(p[-1, -1] - p[-1, 0])
    left, right = np.linalg.norm(p[-1, 0] - p[0, 0]), np.linalg.norm(p[-1, -1] - p[0, -1])
    size = (top + bottom + left + right) / 4
    tilt_x, tilt_y = (top - bottom) / max(size, 1), (left - right) / max(size, 1)
    return np.array([center[0], center[1], size, tilt_x * 200, tilt_y * 200])


def save_result(res, size, pattern, args, note):
    ok, _ = cc.verdict(res, size)
    out = pathlib.Path(args.out)
    if not ok:
        out = out.with_suffix(".suspect.yaml")
    cc.save_yaml(out, res, size, pattern, args.square, note=note)
    return f"저장: {out}" + ("" if ok else "   (판정 실패 — 뷰어는 이 파일을 쓰지 않는다)")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cols", type=int, default=9, help="내부 코너 가로 개수 (칸 수 - 1)")
    ap.add_argument("--rows", type=int, default=6, help="내부 코너 세로 개수")
    ap.add_argument("--square", type=float, default=25.0, help="칸 한 변 실측 mm (자로 잴 것)")
    ap.add_argument("--target", type=int, default=30, help="목표 이미지 수")
    ap.add_argument("--need", type=int, default=3, help="커버리지 칸마다 필요한 횟수")
    ap.add_argument("--device", default="/dev/video0")
    ap.add_argument("--gamma", type=float, default=0.55)
    ap.add_argument("--out", default=str(ROOT / "config/camera_left.yaml"))
    ap.add_argument("--from-dir", help="저장된 이미지 폴더로 다시 계산만 한다 (카메라 불필요)")
    ap.add_argument("--resume", help="이 폴더의 이미지를 불러와 이어서 찍는다")
    ap.add_argument("--fix-focal", type=float, default=None, nargs="?", const=cc.SPEC_FOCAL_PX,
                    help=f"초점거리를 고정 (값 생략 시 렌즈 사양 {cc.SPEC_FOCAL_PX:.0f}px). "
                         "보드를 크게 기울이기 어려울 때 쓴다")
    ap.add_argument("--zero-tangent", action="store_true", help="접선 왜곡을 0으로 고정")
    args = ap.parse_args()
    pattern = (args.cols, args.rows)

    if args.from_dir:
        files = sorted(pathlib.Path(args.from_dir).glob("img_*.png"))
        sets, size = [], None
        for f in files:
            g = cv2.imread(str(f), 0)
            size = (g.shape[1], g.shape[0])
            ok, c = cc.find_corners(g, pattern)
            if ok:
                sets.append(c)
        print(f"{len(files)}장 중 {len(sets)}장 검출")
        res = cc.calibrate_robust(sets, size, pattern, args.square,
                                  fix_focal=args.fix_focal, zero_tangent=args.zero_tangent)
        print(cc.report(res, size))
        print(save_result(res, size, pattern, args, note=f"from {args.from_dir}"))
        return 0

    if args.resume:
        session = pathlib.Path(args.resume)
    else:
        session = ROOT / "data/calib" / dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    session.mkdir(parents=True, exist_ok=True)
    lut = np.array([((i / 255.0) ** args.gamma) * 255 for i in range(256)]).astype(np.uint8)

    cap = ocams.open_camera(args.device)
    win = "Camera calibration  [space]save [a]uto [z]undo [c]alibrate [u]ndistort [q]uit"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1280, 720)
    print(__doc__)
    print(f"패턴: 내부 코너 {pattern[0]}x{pattern[1]}, 칸 {args.square} mm   저장 폴더: {session}")

    sets: list[np.ndarray] = []
    sigs: list[np.ndarray] = []
    files: list[pathlib.Path] = []
    tilts: list[float] = []
    for f in sorted(session.glob("img_*.png")):
        ok0, c0 = cc.find_corners(cv2.imread(str(f), 0), pattern)
        if ok0:
            sets.append(c0); sigs.append(pose_signature(c0, pattern)); files.append(f)
            tilts.append(cc.board_tilt_deg(c0, pattern, (1280, 720)))
    if sets:
        print(f"이어서 찍기: 기존 {len(sets)}장 불러옴", flush=True)
    auto, undist = True, False
    gains = None
    last_corners, stable_since = None, None
    res = None
    flash = 0
    msg = ""
    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.005)
                continue
            left, _ = ocams.separate_stereo(frame)
            img = ocams.to_bgr(left)
            if gains is None:
                gains = ocams.gray_world_gains(img)
            img = cv2.LUT(ocams.apply_gains(img, gains), lut)
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            size = (img.shape[1], img.shape[0])

            found, corners = cc.find_corners(gray, pattern, fast=True)
            now = time.monotonic()
            if found:
                if last_corners is not None and np.abs(corners - last_corners).max() < 3.0:
                    stable_since = stable_since or now
                else:
                    stable_since = None
                last_corners = corners
            else:
                last_corners, stable_since = None, None

            want_save = False
            if found and auto and stable_since and now - stable_since > 0.6:
                sig = pose_signature(corners, pattern)
                if not sigs or min(np.linalg.norm(sig - s) for s in sigs) > 60:
                    want_save = True

            key = cv2.waitKey(1) & 0xFF
            if key == ord(" ") and found:
                want_save = True

            if want_save:
                ok2, fine = cc.find_corners(gray, pattern)      # 정밀 검출
                if ok2:
                    n = 0
                    while (session / f"img_{n:03d}.png").exists():
                        n += 1
                    f = session / f"img_{n:03d}.png"
                    cv2.imwrite(str(f), gray)
                    sets.append(fine); sigs.append(pose_signature(fine, pattern)); files.append(f)
                    tilts.append(cc.board_tilt_deg(fine, pattern, size))
                    flash = 6
                    stable_since = None
                    msg = f"저장 {len(sets)}장"
                    print(msg, flush=True)

            vis = img.copy()
            if undist and res is not None:
                vis = cv2.undistort(vis, res["K"], res["D"])
            grid = cc.coverage(sets, size, CELLS)
            vis = draw_coverage(vis, grid, args.need)
            if found and not undist:
                cv2.drawChessboardCorners(vis, pattern, corners, True)
            if flash:
                cv2.rectangle(vis, (0, 0), (size[0] - 1, size[1] - 1), (255, 255, 255), 12)
                flash -= 1

            done_cells = int((grid >= args.need).sum())
            n_tilted = sum(1 for a in tilts if a >= 25)
            cur_tilt = cc.board_tilt_deg(corners, pattern, size) if found else None
            put(vis, (f"tilt now: {cur_tilt:4.0f} deg" if cur_tilt is not None else "tilt now:  -")
                + f"   tilted(>=25deg) images: {n_tilted}/8",
                (16, size[1] - 82),
                (0, 255, 0) if (cur_tilt or 0) >= 25 else (0, 200, 255))
            status = (f"images {len(sets)}/{args.target}  coverage {done_cells}/{grid.size} cells  "
                      f"auto:{'ON' if auto else 'off'}  board:{'FOUND' if found else '-'}"
                      + (f"  stable {now - stable_since:.1f}s" if stable_since else ""))
            put(vis, status, (16, size[1] - 50), (0, 255, 0) if found else (255, 255, 255))
            if n_tilted < 8 and not args.fix_focal:
                hint = "TILT the board 30-45 deg (forward/back/left/right) - focal length needs it"
            elif done_cells < grid.size or len(sets) < args.target:
                hint = "move board to RED/ORANGE cells, keep some tilt, vary distance"
            else:
                hint = "enough images - press [c] to calibrate"
            put(vis, hint, (16, size[1] - 18))
            if res is not None:
                K = res["K"]
                put(vis, f"RMS {res['rms']:.3f}px  fx {K[0,0]:.0f} fy {K[1,1]:.0f}  "
                         f"cx {K[0,2]:.0f} cy {K[1,2]:.0f}  [u]ndistort:{'ON' if undist else 'off'}",
                    (16, 30), (0, 255, 0) if res["rms"] < 0.5 else (0, 170, 255))
            cv2.imshow(win, vis)

            if key == ord("q"):
                break
            elif key == ord("a"):
                auto = not auto
            elif key == ord("u"):
                undist = not undist
            elif key == ord("z") and sets:
                sets.pop(); sigs.pop(); tilts.pop(); f = files.pop(); f.unlink(missing_ok=True)
                print(f"취소 → {len(sets)}장", flush=True)
            elif key == ord("c"):
                if len(sets) < 10:
                    print(f"최소 10장이 필요하다 (현재 {len(sets)}장)", flush=True)
                    continue
                res = cc.calibrate_robust(sets, size, pattern, args.square,
                                          fix_focal=args.fix_focal, zero_tangent=args.zero_tangent)
                print("\n" + cc.report(res, size), flush=True)
                print(save_result(res, size, pattern, args, note=f"images in {session}") + "\n",
                      flush=True)
    finally:
        cap.release()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
