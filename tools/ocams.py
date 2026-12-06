#!/usr/bin/env python3
"""
oCamS-1CGN-U 캡처 공용 모듈.

이 카메라는 좌/우 영상을 packed YUYV의 두 바이트 평면에 나눠 담는다.
좌우가 가로로 이어붙어 있지 않다 — frame[:, :1280] 식으로 자르면 깨진다.
각 평면은 Bayer GRBG raw 이고, 컬러로 보려면 디모자이크가 필요하다.

출처: ~/문서/ocams.py (2026-08-05 실물 확인본)
"""
from __future__ import annotations

import numpy as np
import cv2

WIDTH, HEIGHT, FPS = 1280, 720, 30
# 2026-09-18 실측 교정: GR 로 두면 R 과 B 가 뒤바뀐다 (손이 파랗게 나왔다).
# 같은 장면에서 R·B 를 맞바꾸면 피부 색상각이 220° → 30° 로 정상이 된다.
BAYER_TO_BGR = cv2.COLOR_BayerGB2BGR
MIN_GAIN, MAX_GAIN = 0.25, 4.0


def open_camera(device: str = "/dev/video0") -> cv2.VideoCapture:
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"{device} 를 열 수 없다")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc("Y", "U", "Y", "V"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)   # 원본 packed 바이트 유지
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def separate_stereo(frame: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """packed 프레임 → (left_bayer, right_bayer)"""
    raw = np.ascontiguousarray(frame, dtype=np.uint8).reshape(-1)
    expected = WIDTH * HEIGHT * 2
    if raw.size != expected:
        raise RuntimeError(
            f"packed 바이트가 아니다. {expected} 기대, {raw.size} 수신 (shape={frame.shape}). "
            "CAP_PROP_CONVERT_RGB=0 이 먹지 않았을 수 있다."
        )
    packed = raw.reshape(HEIGHT, WIDTH, 2)
    right_bayer = packed[:, :, 0].copy()
    left_bayer = packed[:, :, 1].copy()
    return left_bayer, right_bayer


def to_bgr(bayer: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(bayer, BAYER_TO_BGR)


def gray_world_gains(image_bgr: np.ndarray) -> np.ndarray:
    """중앙 영역 기준 gray-world B/G/R 게인."""
    h, w = image_bgr.shape[:2]
    roi = image_bgr[h // 4:3 * h // 4, w // 4:3 * w // 4].astype(np.float32)
    bright = roi.mean(axis=2)
    valid = (bright > 20.0) & (bright < 235.0)
    if np.count_nonzero(valid) < 100:
        return np.ones(3, dtype=np.float32)
    means = np.array([roi[:, :, c][valid].mean() for c in range(3)], dtype=np.float32)
    gains = float(means.mean()) / np.maximum(means, 1e-6)
    return np.clip(gains, MIN_GAIN, MAX_GAIN)


def apply_gains(image_bgr: np.ndarray, gains: np.ndarray) -> np.ndarray:
    out = image_bgr.astype(np.float32) * gains.reshape(1, 1, 3)
    return np.clip(out, 0, 255).astype(np.uint8)


def grab(device: str = "/dev/video0", warmup: int = 12, auto_wb: bool = True):
    """프레임 하나를 잡아 (left_bgr, right_bgr) 반환. 노출 안정화를 위해 warmup 장 버린다."""
    cap = open_camera(device)
    try:
        left = right = None
        for _ in range(max(1, warmup)):
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            lb, rb = separate_stereo(frame)
            left, right = to_bgr(lb), to_bgr(rb)
        if left is None:
            raise RuntimeError("프레임을 받지 못했다")
        if auto_wb:
            left = apply_gains(left, gray_world_gains(left))
            right = apply_gains(right, gray_world_gains(right))
        return left, right
    finally:
        cap.release()
