"""
단안(oCamS 왼쪽) 카메라 내부 파라미터 캘리브레이션 계산부.

GUI(calibrate_camera.py)와 분리해 저장된 이미지로도 다시 계산할 수 있게 했다.
"""
from __future__ import annotations

import datetime as _dt
import pathlib

import cv2
import numpy as np

FLAGS_SB = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY


def find_corners(gray: np.ndarray, pattern: tuple[int, int], fast: bool = False):
    """(ok, corners Nx1x2). pattern = (내부코너 가로, 세로)"""
    if fast:
        # 미리보기용: 절반 크기에서 빠르게
        small = cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        ok, c = cv2.findChessboardCorners(
            small, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
            | cv2.CALIB_CB_FAST_CHECK)
        return ok, (c * 2.0 if ok else None)
    ok, c = cv2.findChessboardCornersSB(gray, pattern, FLAGS_SB)
    return ok, c


def object_points(pattern: tuple[int, int], square_mm: float) -> np.ndarray:
    cols, rows = pattern
    obj = np.zeros((rows * cols, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_mm
    return obj


def coverage(corner_sets, size, cells=(8, 5)):
    """이미지를 cells 격자로 나눠 각 칸에 코너가 들어온 횟수."""
    w, h = size
    grid = np.zeros((cells[1], cells[0]), int)
    for c in corner_sets:
        pts = c.reshape(-1, 2)
        gx = np.clip((pts[:, 0] / w * cells[0]).astype(int), 0, cells[0] - 1)
        gy = np.clip((pts[:, 1] / h * cells[1]).astype(int), 0, cells[1] - 1)
        hit = np.zeros_like(grid)
        hit[gy, gx] = 1
        grid += hit
    return grid


# k3 는 넓은 화각 가장자리까지 촘촘한 데이터가 있을 때만 의미가 있다.
# 데이터가 부족하면 k1~k3 와 초점거리가 서로를 상쇄하는 엉뚱한 해로 간다
# (2026-09-17: 10장, 기울기 ≤18° 에서 fx 2589 / k2 +20 / k3 -124 가 나왔다).
DEFAULT_FLAGS = cv2.CALIB_FIX_K3

# oCamS-1CGN-U 는 가로 화각이 대략 55~70°. 이 범위를 크게 벗어나면 결과를 의심한다.
EXPECTED_HFOV = (45.0, 80.0)
# 렌즈 사양 (매뉴얼 p.26): 초점거리 3.6mm ±5%, 센서 AR0135C 화소 3.75µm
#   → 3.6 / 0.00375 = 960 px (912~1008)
SPEC_FOCAL_PX = 960.0
SPEC_FOCAL_TOL = 0.05
NOMINAL_F = SPEC_FOCAL_PX


def board_tilt_deg(corners, pattern, size, f=NOMINAL_F):
    """대략적인 초점거리로 보드가 카메라 광축에 대해 얼마나 기울었는지 추정."""
    K = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1]], float)
    ok, r, _ = cv2.solvePnP(object_points(pattern, 1.0), corners, K, None)
    if not ok:
        return float("nan")
    R, _ = cv2.Rodrigues(r)
    return float(np.degrees(np.arccos(min(1.0, abs(R[2, 2])))))


def calibrate(corner_sets, size, pattern, square_mm, flags=DEFAULT_FLAGS,
              fix_focal: float | None = None, zero_tangent: bool = False):
    """fix_focal: 초점거리를 이 값(px)으로 고정한다.
    보드를 크게 기울인 사진이 없으면 초점거리는 데이터로 정해지지 않는다
    (f 를 800~1250 어디에 둬도 오차가 같다). 이 프로젝트는 보드를 호모그래피로
    다루므로, 사양 범위 안에서 f 를 바꿔도 왜곡 보정 결과 차이는 0.15px 이하다."""
    obj = object_points(pattern, square_mm)
    objs = [obj] * len(corner_sets)
    K0 = None
    if zero_tangent:
        flags |= cv2.CALIB_ZERO_TANGENT_DIST
    if fix_focal:
        K0 = np.array([[fix_focal, 0, size[0] / 2], [0, fix_focal, size[1] / 2], [0, 0, 1]], float)
        flags |= (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_FOCAL_LENGTH
                  | cv2.CALIB_FIX_ASPECT_RATIO)
    rms, K, D, rvecs, tvecs, std_in, _, per = cv2.calibrateCameraExtended(
        objs, corner_sets, size, K0, None, flags=flags)
    std_in = std_in.ravel()
    return {"rms": float(rms), "K": K, "D": D.ravel(), "per_image": per.ravel().tolist(),
            "rvecs": rvecs, "tvecs": tvecs,
            "fx_std": float(std_in[0]), "fy_std": float(std_in[1]),
            "cx_std": float(std_in[2]), "cy_std": float(std_in[3]),
            "tilts": [board_tilt_deg(c, pattern, size) for c in corner_sets],
            "fixed_focal": fix_focal, "zero_tangent": zero_tangent}


def verdict(res, size):
    """(ok, 이유 목록). ok 가 아니면 설정 파일에 저장하지 않는다."""
    K, D = res["K"], res["D"]
    reasons = []
    fixed = res.get("fixed_focal")
    if not fixed:
        # 초점거리를 데이터로 추정했을 때만 사양과 비교한다
        lo, hi = SPEC_FOCAL_PX * (1 - 3 * SPEC_FOCAL_TOL), SPEC_FOCAL_PX * (1 + 3 * SPEC_FOCAL_TOL)
        if not (lo <= K[0, 0] <= hi):
            reasons.append(f"fx {K[0,0]:.0f} 가 렌즈 사양({SPEC_FOCAL_PX:.0f}px ±15%) 밖")
        if res["fx_std"] / K[0, 0] > 0.02:
            reasons.append(f"초점거리 불확실성 ±{res['fx_std']/K[0,0]:.1%} (>2%)")
    if abs(K[0, 2] - size[0] / 2) > 0.1 * size[0] or abs(K[1, 2] - size[1] / 2) > 0.1 * size[1]:
        reasons.append(f"주점 ({K[0,2]:.0f}, {K[1,2]:.0f}) 이 중앙에서 10% 이상 벗어남")
    if abs(D[0]) > 1.5 or abs(D[1]) > 3.0:
        reasons.append(f"왜곡 계수 비정상 k1 {D[0]:+.2f} k2 {D[1]:+.2f}")
    if res["rms"] > 1.0:
        reasons.append(f"재투영 오차 {res['rms']:.2f}px (>1.0)")
    tilted = sum(1 for a in res["tilts"] if a >= 25)
    if not fixed and tilted < 5:
        reasons.append(f"25° 이상 기울인 사진 {tilted}장 (5장 이상 필요) — "
                       f"--fix-focal {SPEC_FOCAL_PX:.0f} 로 사양값을 쓰는 방법도 있다")
    return (not reasons), reasons


def calibrate_robust(corner_sets, size, pattern, square_mm, drop_factor=2.5, min_images=10,
                     **kw):
    """오차가 유난히 큰 이미지를 한 번 걸러내고 다시 계산한다."""
    res = calibrate(corner_sets, size, pattern, square_mm, **kw)
    per = np.array(res["per_image"])
    keep = per <= max(0.5, drop_factor * np.median(per))
    dropped = [i for i, k in enumerate(keep) if not k]
    if dropped and keep.sum() >= min_images:
        res = calibrate([c for c, k in zip(corner_sets, keep) if k], size, pattern, square_mm, **kw)
        res["dropped"] = dropped
        res["used"] = int(keep.sum())
    else:
        res["dropped"] = []           # 장수가 부족하면 빼지 않는다
        res["used"] = len(corner_sets)
    return res


def save_yaml(path: pathlib.Path, res, size, pattern, square_mm, note: str = "") -> None:
    K, D = res["K"], res["D"]
    fovx, fovy, *_ = cv2.calibrationMatrixValues(K, size, 0, 0)
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_WRITE)
    fs.write("date", _dt.datetime.now().isoformat(timespec="seconds"))
    fs.write("camera", "oCamS-1CGN-U left")
    fs.write("image_width", int(size[0]))
    fs.write("image_height", int(size[1]))
    fs.write("pattern_inner_corners", np.array(pattern, np.int32))
    fs.write("square_mm", float(square_mm))
    fs.write("images_used", int(res["used"]))
    fs.write("rms_px", float(res["rms"]))
    if res.get("fixed_focal"):
        fs.write("focal_source", f"lens spec 3.6mm / 3.75um pixel = {res['fixed_focal']:.0f}px (+-5%), fixed")
    else:
        fs.write("focal_source", "estimated from images")
    fs.write("tangential_distortion", "fixed to 0" if res.get("zero_tangent") else "estimated")
    fs.write("camera_matrix", K)
    fs.write("distortion_coefficients", D.reshape(1, -1))
    fs.write("fov_deg", np.array([fovx, fovy]))
    if note:
        fs.write("note", note)
    fs.release()


def load_yaml(path: pathlib.Path):
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        return None
    K = fs.getNode("camera_matrix").mat()
    D = fs.getNode("distortion_coefficients").mat()
    rms = fs.getNode("rms_px").real()
    fs.release()
    if K is None:
        return None
    return {"K": K, "D": None if D is None else D.ravel(), "rms": rms}


def report(res, size) -> str:
    K, D = res["K"], res["D"]
    w, h = size
    fovx, fovy, *_ = cv2.calibrationMatrixValues(K, size, 0, 0)
    tilts = np.array(res.get("tilts", []), float)
    lines = [
        f"사용 이미지 {res['used']}장" + (f" (오차 큰 {len(res['dropped'])}장 제외)" if res["dropped"] else ""),
        f"재투영 오차 RMS {res['rms']:.3f} px",
        (f"fx {K[0,0]:.1f}  fy {K[1,1]:.1f}   (렌즈 사양값으로 고정, ±5%)" if res.get("fixed_focal") else
         f"fx {K[0,0]:.1f} ±{res.get('fx_std', 0):.1f}  fy {K[1,1]:.1f} ±{res.get('fy_std', 0):.1f}"
         f"   (불확실성 {res.get('fx_std', 0)/K[0,0]:.1%}, fx·fy 차이 {abs(K[0,0]-K[1,1])/K[0,0]:.1%})"),
        f"cx {K[0,2]:.1f}  cy {K[1,2]:.1f}   (중앙 {w/2:.0f}, {h/2:.0f} 에서 {K[0,2]-w/2:+.0f}, {K[1,2]-h/2:+.0f} px)",
        f"화각 {fovx:.1f}° × {fovy:.1f}°",
        "왜곡 k1 k2 p1 p2 k3 = " + " ".join(f"{v:+.4f}" for v in D[:5]),
    ]
    if tilts.size:
        lines.append(f"기울기: 25° 이상 {int((tilts >= 25).sum())}장, 최대 {np.nanmax(tilts):.0f}°, "
                     f"중앙값 {np.nanmedian(tilts):.0f}°")
    ok, reasons = verdict(res, size)
    lines.append("판정: " + ("✅ 사용 가능" if ok else "❌ 사용 불가 — 설정 파일에 저장하지 않음"))
    warn = []
    if abs(K[1, 2] - h / 2) > 0.1 * h or abs(K[0, 2] - w / 2) > 0.1 * w:
        warn.append("주점이 중앙에서 많이 벗어남 — 화면 가장자리/모서리 커버리지 부족 의심")
    if abs(K[0, 0] - K[1, 1]) / K[0, 0] > 0.03:
        warn.append("fx·fy 차이가 3% 이상 — 기울인 자세가 부족하거나 보드가 평평하지 않음")
    return "\n".join(lines + [f"⚠ {x}" for x in warn + reasons])
