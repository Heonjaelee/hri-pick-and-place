"""
카메라 왜곡 보정 (config/camera_left.yaml).

프레임을 받자마자 한 번 펴고, 이후 모든 처리(보드·물체 검출, 격자 보정,
Quest 송신)를 펴진 영상에서 한다. 새 카메라 행렬은 원래 K 를 그대로 써서
픽셀 크기(초점거리 960px)가 유지된다 → 높이 추정 식도 그대로 맞는다.

Quest 는 펴진 영상을 보고 UV 를 만들므로, PC 가 UV × 해상도로 되돌린 좌표도
펴진 영상 기준이 된다. 검출 좌표와 같은 좌표계라 따로 변환할 필요가 없다.
"""
from __future__ import annotations

import pathlib

import cv2
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
DEFAULT_CALIB = ROOT / "config/camera_left.yaml"


class Undistorter:
    def __init__(self, K: np.ndarray, D: np.ndarray, size: tuple[int, int]) -> None:
        self.K = np.asarray(K, float)
        self.D = np.asarray(D, float).ravel()
        self.size = tuple(size)
        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            self.K, self.D, None, self.K, self.size, cv2.CV_16SC2)
        # 원본 밖에서 가져오는(검게 비는) 출력 픽셀 비율
        mx, my = cv2.initUndistortRectifyMap(self.K, self.D, None, self.K, self.size, cv2.CV_32FC1)
        w, h = self.size
        outside = (mx < 0) | (mx > w - 1) | (my < 0) | (my > h - 1)
        self.empty_fraction = float(outside.mean())

    @classmethod
    def from_config(cls, path: pathlib.Path = DEFAULT_CALIB) -> "Undistorter | None":
        fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
        if not fs.isOpened():
            return None
        K = fs.getNode("camera_matrix").mat()
        D = fs.getNode("distortion_coefficients").mat()
        w = int(fs.getNode("image_width").real())
        h = int(fs.getNode("image_height").real())
        fs.release()
        if K is None or D is None or not w or not h:
            return None
        return cls(K, D, (w, h))

    def __call__(self, image: np.ndarray) -> np.ndarray:
        if (image.shape[1], image.shape[0]) != self.size:
            return image            # 해상도가 다르면 적용하지 않는다 (좌표가 틀어진다)
        return cv2.remap(image, self.map1, self.map2, cv2.INTER_LINEAR)

    def undistort_points(self, pts: np.ndarray) -> np.ndarray:
        return cv2.undistortPoints(np.asarray(pts, np.float32).reshape(-1, 1, 2),
                                   self.K, self.D, P=self.K).reshape(-1, 2)
